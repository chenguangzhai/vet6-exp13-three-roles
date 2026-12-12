/**
  * 4G 层（ML307C-DL-CN / 中移物联）：AT 指令 + MQTT 状态机 + 周期上报
  *
  * 状态流：
  *   IDLE（等模块上电 3s）→ PROBE（AT / ATE0，800ms×5）
  *   → SIM（AT+CPIN?）→ CFUN（AT+CFUN=1、AT+CEREG=2）
  *   → CEREG（轮询 AT+CEREG? 等 stat=1/5）
  *   → PDP（轮询 AT+MIPCALL? 等 +MIPCALL: x,1,"ip"）
  *   → MQTT_CFG（clean / keepalive / pingreq / encoding 四条）
  *   → MQTT_CONN（AT+MQTTCONN，等 +MQTTURC: "conn",1,0）
  *   → MQTT_SUB（订 Clinet_team_1_1 + Client_team_1_1）
  *   → READY（每 2s AT+MQTTPUB 一条上报 JSON）
  * 任一步反复失败 → FAIL，等 5s 从 PROBE 重来。
  *
  * 关键 AT 行为（和 ESP-AT 不一样，别照抄）：
  *   - 发布要两步：AT+MQTTPUB=... 之后模块回一个 **单独的 '>'**（后面没有换行），
  *     再发原始 JSON 字节（不带 CRLF），最后才回 OK。
  *   - 连接结果靠 URC `+MQTTURC: "conn",1,<错误码>`，错误码 0 = 成功。
  *   - 上电不控 PWRKEY（裸模块直接上电），等 3s 再探活。
  */
#include "ml307.h"

#include <stdio.h>
#include <string.h>

#include "board.h"
#include "flash_param.h"
#include "modbus_rtu.h"
#include "sensor.h"      /* 温湿度/光照合并数据源（2026-12-12） */
#include "adc_sensor.h"  /* PC0 光照 / PC1 烟雾 */   /* 温湿度真值从这里取（Modbus_Data） */

/* ================== 内部参数 ================== */
#define ML307_LINE_MAX        160U   /* 单行 AT 响应上限，超出丢弃 */
#define ML307_CMD_MAX         192U   /* 单条 AT 指令上限 */
#define ML307_PAYLOAD_MAX     128U   /* JSON 上行上限 */

#define ML307_BOOT_MS         3000U  /* 裸模块上电后等这么久再探活 */
#define ML307_PROBE_MS        800U   /* 单次 AT 探活等多久 */
#define ML307_PROBE_TRIES     5U     /* 探活重试次数 */
#define ML307_AT_MS           2000U  /* 一般 AT 指令等响应超时 */
#define ML307_CEREG_MS        2000U  /* 注网轮询间隔 */
#define ML307_CEREG_TIMEOUT   60000U /* 注网总超时 */
#define ML307_PDP_MS          1000U  /* 拨号轮询间隔 */
#define ML307_PDP_DIAL_MS     10000U /* 迟迟没 IP 就主动发一次 MIPCALL */
#define ML307_PDP_TIMEOUT     30000U /* 拨号总超时 */
#define ML307_CONN_URC_MS     10000U /* 发完 MQTTCONN 等 conn URC 的时间 */
#define ML307_PUB_PROMPT_MS   3000U  /* 等 '>' 提示符 */
#define ML307_PUB_OK_MS       5000U  /* 等发布 OK */
#define ML307_FAIL_RETRY_MS   5000U  /* FAIL 后多久重来 */

typedef enum
{
  ML307_PUB_IDLE = 0,   /* 没有正在发的包 */
  ML307_PUB_PROMPT,     /* 已发 AT+MQTTPUB，等 '>' */
  ML307_PUB_WAIT_OK     /* 已发 payload，等 OK */
} ml307_pub_t;

static struct
{
  ml307_state_t st;       /* 当前状态 */
  uint32_t t_enter;       /* 进入当前状态 / 该步开始的时刻 */
  uint32_t t_state;       /* 最近一次发指令的时刻（发一行就刷新） */
  uint32_t t_report;      /* 上次上报（READY 下按周期触发） */
  uint8_t  tries;         /* PROBE / MQTT_CONN 的重试计数 */
  uint8_t  step;          /* 同一状态内的子步骤（CFUN/CFG/SUB） */

  bool     got_cpin;      /* 见过 +CPIN: READY */
  bool     got_cereg;     /* 注网 stat = 1/5 */
  bool     got_ip;        /* MIPCALL 拿到 IP */
  bool     pdp_dialed;    /* 是否主动发过 AT+MIPCALL=1 */
  bool     conn_ok;       /* +MQTTURC "conn" 成功 */

  int8_t   csq;           /* 信号强度（99 = 未知） */

  ml307_pub_t pub;        /* 发布子状态 */
  uint32_t    t_pub;      /* 发布子状态开始时刻 */
  uint8_t     pub_fail;   /* 连续发布失败次数，>=2 重连 MQTT */

  uint32_t ok_cnt;        /* 收到 OK 的行数 */
  uint32_t err_cnt;       /* 收到 ERROR 的行数 */
  uint32_t pub_cnt;       /* 发布成功次数 */
  uint32_t pub_err_cnt;   /* 发布失败次数 */
  uint32_t reconn_cnt;    /* MQTT 重连次数 */

  char     line[ML307_LINE_MAX];  /* 攒行缓冲 */
  uint16_t line_n;                /* 当前行已攒字节数 */
  char     payload[ML307_PAYLOAD_MAX]; /* 当前待发 JSON */
} s_ml307;

static void ml307_enter(ml307_state_t st);

/* ================== 发送 ================== */

/**
  * 函    数：发一行 AT（自动补 "\r\n"），并刷新 t_state
  */
static void ml307_send_line(const char *s)
{
  char     buf[ML307_CMD_MAX + 2U];
  int      n;

  if (s == NULL)
  {
    return;
  }

  n = snprintf(buf, sizeof(buf), "%s\r\n", s);
  if (n <= 0)
  {
    return;
  }

  Uart_Write(ML307_UART_CH, (const uint8_t *)buf, (uint16_t)n);
  s_ml307.t_state = Board_Millis();

  if (ML307_LOG_EN != 0U)
  {
    printf("[ML307] TX %s\r\n", s);
  }
}

/**
  * 函    数：发原始字节（发布 payload 用，不能补 CRLF）
  */
static void ml307_send_raw(const uint8_t *buf, uint16_t len)
{
  if ((buf == NULL) || (len == 0U))
  {
    return;
  }
  Uart_Write(ML307_UART_CH, buf, len);
  s_ml307.t_state = Board_Millis();
}

/* ================== 组包 ================== */

/**
  * 函    数：组上报 JSON（温湿度取 Modbus 真值，光照发占位值）
  * 参    数：out/cap 输出缓冲及容量
  * 返 回 值：JSON 长度（不含结尾 0），0 = 失败
  * 说    明：Modbus 一帧都没收到（ok_cnt == 0）时用兜底值顶上，
  *           免得上电瞬间网页闪 0℃；首帧到手后自动切真值。
  */
static uint16_t ml307_build_json(char *out, uint16_t cap)
{
  const fp_params_t   *p  = FlashParam_Get();
  const sensor_data_t *sd = Sensor_Data();
  uint16_t             dev = (p != NULL) ? p->device_id : 1U;
  int16_t            tx10 = ML307_FALLBACK_TEMP_X10;
  uint16_t           hx10 = ML307_FALLBACK_HUMI_X10;
  char               tbuf[12];
  int                n;

  if ((out == NULL) || (cap == 0U))
  {
    return 0U;
  }

  /* 有成功帧就用实测值：float 转 x10 整数（四舍五入），JSON 体积保持不变。
     温度可能为负，四舍五入按符号取方向。 */
  if ((sd != NULL) && ((sd->valid_mask & SENSOR_VALID_AIR) != 0U))
  {
    float tf = sd->temp_c * 10.0f;
    float hf = sd->humi_pct * 10.0f;

    tx10 = (int16_t)((tf >= 0.0f) ? (tf + 0.5f) : (tf - 0.5f));
    hx10 = (uint16_t)(hf + 0.5f);
  }

  /* 温度是 x10 的整数，这里拼成 26.5 这种带一位小数的字符串，避免浮点 */
  if (tx10 < 0)
  {
    snprintf(tbuf, sizeof(tbuf), "-%d.%d", (int)((-tx10) / 10), (int)((-tx10) % 10));
  }
  else
  {
    snprintf(tbuf, sizeof(tbuf), "%d.%d", (int)(tx10 / 10), (int)(tx10 % 10));
  }

  n = snprintf(out, cap,
               "{\"device_id\":%u,\"temp\":%s,\"humi\":%u.%u,\"light\":%u}",
               (unsigned)dev, tbuf,
               (unsigned)(hx10 / 10U), (unsigned)(hx10 % 10U),
               (unsigned)Adc_Sensor_Lux());
  if ((n <= 0) || (n >= (int)cap))
  {
    return 0U;
  }

  return (uint16_t)n;
}

/* ================== 状态推进 ================== */

/**
  * 函    数：发 MQTTCONN（参数全在 ml307.h 里改）
  */
static void ml307_send_conn(void)
{
  char cmd[ML307_CMD_MAX];

  if (snprintf(cmd, sizeof(cmd),
               "AT+MQTTCONN=%u,\"%s\",%u,\"%s\",\"%s\",\"%s\"",
               (unsigned)ML307_SOCKET_ID, ML307_SERVER, (unsigned)ML307_PORT,
               ML307_CLIENT_ID, ML307_USER, ML307_PASS) > 0)
  {
    ml307_send_line(cmd);
  }
}

/**
  * 函    数：切到某状态，并把该状态的第一条 AT 发出去
  */
static void ml307_enter(ml307_state_t st)
{
  s_ml307.st = st;
  s_ml307.t_enter = Board_Millis();
  s_ml307.step = 0U;

  switch (st)
  {
    case ML307_ST_IDLE:
      break;

    case ML307_ST_PROBE:
      s_ml307.tries = 0U;
      s_ml307.got_cpin = false;
      ml307_send_line("AT");
      break;

    case ML307_ST_SIM:
      s_ml307.got_cpin = false;
      ml307_send_line("AT+CPIN?");
      break;

    case ML307_ST_CFUN:
      ml307_send_line("AT+CFUN=1");
      break;

    case ML307_ST_CEREG:
      s_ml307.got_cereg = false;
      ml307_send_line("AT+CEREG?");
      break;

    case ML307_ST_PDP:
      s_ml307.got_ip = false;
      s_ml307.pdp_dialed = false;
      ml307_send_line("AT+MIPCALL?");
      break;

    case ML307_ST_MQTT_CFG:
      ml307_send_line("AT+MQTTCFG=\"clean\",1,1");
      break;

    case ML307_ST_MQTT_CONN:
      s_ml307.tries = 0U;
      s_ml307.conn_ok = false;
      ml307_send_conn();
      break;

    case ML307_ST_MQTT_SUB:
      ml307_send_line("AT+MQTTSUB=1,\"" ML307_TOPIC_DOWN "\",1");
      break;

    case ML307_ST_READY:
      s_ml307.pub = ML307_PUB_IDLE;
      s_ml307.pub_fail = 0U;
      s_ml307.t_report = Board_Millis();
      printf("[ML307] 链路就绪：client=[%s] 上行=[%s]\r\n",
             ML307_CLIENT_ID, ML307_TOPIC_UP);
      break;

    case ML307_ST_FAIL:
      s_ml307.tries = 0U;
      printf("[ML307] 失败重来：查供电(3.8V)/TX-RX 交叉/共地/波特率 115200/卡是否插好\r\n");
      break;

    default:
      break;
  }
}

/**
  * 函    数：发布失败收尾（连续两次就重连 MQTT）
  */
static void ml307_pub_fail(void)
{
  s_ml307.pub = ML307_PUB_IDLE;
  s_ml307.pub_err_cnt++;
  s_ml307.pub_fail++;

  printf("[ML307] 发布失败（累计 %lu 次，连续 %u 次）\r\n",
         (unsigned long)s_ml307.pub_err_cnt, (unsigned)s_ml307.pub_fail);

  if (s_ml307.pub_fail >= 2U)
  {
    s_ml307.pub_fail = 0U;
    s_ml307.reconn_cnt++;
    ml307_enter(ML307_ST_MQTT_CONN);
  }
}

/**
  * 函    数：MQTT 连接失败/超时后重试
  */
static void ml307_conn_retry(void)
{
  s_ml307.tries++;
  if (s_ml307.tries >= 3U)
  {
    ml307_enter(ML307_ST_FAIL);
    return;
  }
  s_ml307.t_state = Board_Millis();
  ml307_send_conn();
}

/**
  * 函    数：发当前这条待发 JSON
  */
static void ml307_start_publish(void)
{
  char     cmd[ML307_CMD_MAX];
  uint16_t len = ml307_build_json(s_ml307.payload, (uint16_t)sizeof(s_ml307.payload));

  if (len == 0U)
  {
    return;
  }

  if (snprintf(cmd, sizeof(cmd), "AT+MQTTPUB=1,\"" ML307_TOPIC_UP "\",1,0,0,%u",
               (unsigned)len) <= 0)
  {
    return;
  }

  s_ml307.pub = ML307_PUB_PROMPT;
  s_ml307.t_pub = Board_Millis();
  ml307_send_line(cmd);
}

/* ================== 响应解析 ================== */

/**
  * 函    数：MQTT 参数下一条（clean→keepalive→pingreq→encoding→CONN）
  * 注    意：任何一条回 ERROR 也照样往下走，个别固件少一两条参数不影响连接
  */
static void ml307_cfg_next(void)
{
  s_ml307.step++;

  switch (s_ml307.step)
  {
    case 1U: ml307_send_line("AT+MQTTCFG=\"keepalive\",1,60"); break;
    case 2U: ml307_send_line("AT+MQTTCFG=\"pingreq\",1,60");   break;
    case 3U: ml307_send_line("AT+MQTTCFG=\"encoding\",1,0,1"); break;
    default: ml307_enter(ML307_ST_MQTT_CONN);                  break;
  }
}

/**
  * 函    数：收到 OK
  */
static void ml307_on_ok(void)
{
  s_ml307.ok_cnt++;

  if (s_ml307.pub == ML307_PUB_WAIT_OK)
  {
    s_ml307.pub = ML307_PUB_IDLE;
    s_ml307.pub_fail = 0U;
    s_ml307.pub_cnt++;
    if (ML307_LOG_EN != 0U)
    {
      printf("[ML307] 上报成功 #%lu\r\n", (unsigned long)s_ml307.pub_cnt);
    }
    return;
  }

  switch (s_ml307.st)
  {
    case ML307_ST_PROBE:
      if (s_ml307.step == 0U)
      {
        s_ml307.step = 1U;
        ml307_send_line("ATE0");     /* 关回显，响应里少一坨噪音 */
      }
      else
      {
        ml307_enter(ML307_ST_SIM);
      }
      break;

    case ML307_ST_SIM:
      /* AT+CPIN? 回 OK 但前面没等到 +CPIN: READY，说明卡没就绪 */
      ml307_enter(s_ml307.got_cpin ? ML307_ST_CFUN : ML307_ST_FAIL);
      break;

    case ML307_ST_CFUN:
      if (s_ml307.step == 0U)
      {
        s_ml307.step = 1U;
        ml307_send_line("AT+CEREG=2");   /* 开 2 号上报：URC 带位置信息 */
      }
      else
      {
        ml307_enter(ML307_ST_CEREG);
      }
      break;

    case ML307_ST_MQTT_CFG:
      ml307_cfg_next();
      break;

    case ML307_ST_MQTT_CONN:
      /* CONN 的 OK 只表示指令收下了，连没连上看后面的 conn URC */
      s_ml307.t_state = Board_Millis();
      break;

    case ML307_ST_MQTT_SUB:
      if (s_ml307.step == 0U)
      {
        s_ml307.step = 1U;
        ml307_send_line("AT+MQTTSUB=1,\"" ML307_TOPIC_DOWN_ALT "\",1");
      }
      else
      {
        ml307_enter(ML307_ST_READY);
      }
      break;

    case ML307_ST_CEREG:
    case ML307_ST_PDP:
    default:
      /* 这些状态靠 URC / 轮询推进，OK 本身不做什么 */
      break;
  }
}

/**
  * 函    数：收到 ERROR / +CME ERROR / +CMS ERROR
  */
static void ml307_on_error(void)
{
  s_ml307.err_cnt++;

  if (s_ml307.pub != ML307_PUB_IDLE)
  {
    ml307_pub_fail();
    return;
  }

  switch (s_ml307.st)
  {
    case ML307_ST_PROBE:
      if (s_ml307.step == 1U)
      {
        ml307_enter(ML307_ST_SIM);    /* ATE0 个别固件不支持，不致命 */
      }
      break;

    case ML307_ST_CFUN:
      /* CFUN 已 OK 时 ERROR 多半来自 AT+CEREG=2，继续往下走 */
      ml307_enter(ML307_ST_CEREG);
      break;

    case ML307_ST_MQTT_CFG:
      /* 某条 CFG 不支持就跳过，别卡死整条链路 */
      ml307_cfg_next();
      break;

    case ML307_ST_MQTT_CONN:
      ml307_conn_retry();
      break;

    case ML307_ST_MQTT_SUB:
      /* 第二个拼写订阅失败不影响主主题 */
      if (s_ml307.step == 0U)
      {
        s_ml307.step = 1U;
        ml307_send_line("AT+MQTTSUB=1,\"" ML307_TOPIC_DOWN_ALT "\",1");
      }
      else
      {
        ml307_enter(ML307_ST_READY);
      }
      break;

    case ML307_ST_CEREG:
    case ML307_ST_PDP:
      break;   /* 轮询偶发 ERROR，下一轮继续 */

    default:
      ml307_enter(ML307_ST_FAIL);
      break;
  }
}

/**
  * 函    数：解析一行响应
  * 参    数：line 已去掉 \r\n 的行
  */
static void ml307_handle_line(const char *line)
{
  int n1 = 0;
  int n2 = 0;

  if (ML307_LOG_EN != 0U)
  {
    printf("[ML307] RX %s\r\n", line);
  }

  /* ---- 通用结果 ---- */
  if (strcmp(line, "OK") == 0)
  {
    ml307_on_ok();
    return;
  }

  if ((strncmp(line, "ERROR", 5U) == 0) ||
      (strncmp(line, "+CME ERROR", 10U) == 0) ||
      (strncmp(line, "+CMS ERROR", 10U) == 0))
  {
    ml307_on_error();
    return;
  }

  /* ---- 网络信息 URC / 查询响应 ---- */
  if (strstr(line, "+CPIN: READY") != NULL)
  {
    s_ml307.got_cpin = true;
    return;
  }

  if (strncmp(line, "+CSQ:", 5U) == 0)
  {
    if (sscanf(line + 5, "%d,%d", &n1, &n2) == 2)
    {
      s_ml307.csq = (int8_t)n1;
    }
    return;
  }

  if (strncmp(line, "+CEREG:", 7U) == 0)
  {
    int cnt = sscanf(line + 7, "%d,%d", &n1, &n2);
    int stat = (cnt >= 2) ? n2 : n1;

    if ((stat == 1) || (stat == 5))
    {
      s_ml307.got_cereg = true;
    }
    return;
  }

  if (strncmp(line, "+MIPCALL:", 9U) == 0)
  {
    char ip[40];
    int  ctx = 0;
    int  stt = 0;
    int  cnt;

    memset(ip, 0, sizeof(ip));
    cnt = sscanf(line + 9, "%d,%d,\"%39[^\"]\"", &ctx, &stt, ip);
    if (cnt >= 2)
    {
      if ((stt == 1) && (cnt == 3) && (ip[0] != '\0'))
      {
        s_ml307.got_ip = true;
      }
    }
    return;
  }

  /* ---- MQTT URC ---- */
  if (strncmp(line, "+MQTTURC:", 9U) == 0)
  {
    int id = 0;
    int code = 0;

    if (strstr(line, "\"conn\"") != NULL)
    {
      /* +MQTTURC: "conn",<id>,<错误码>，0 = 连上 */
      if (sscanf(line + 9, " \"%*[^\"]\",%d,%d", &id, &code) == 2)
      {
        if (code == 0)
        {
          s_ml307.conn_ok = true;
          if ((s_ml307.st == ML307_ST_MQTT_CONN) ||
              (s_ml307.st == ML307_ST_MQTT_SUB))
          {
            ml307_enter(ML307_ST_MQTT_SUB);
          }
        }
        else
        {
          printf("[ML307] MQTT 连接被拒/断开，错误码 %d\r\n", code);
          if (s_ml307.st == ML307_ST_READY)
          {
            s_ml307.reconn_cnt++;
            ml307_enter(ML307_ST_MQTT_CONN);
          }
          else if (s_ml307.st == ML307_ST_MQTT_CONN)
          {
            ml307_conn_retry();
          }
        }
      }
    }
    else if (strstr(line, "\"publish\"") != NULL)
    {
      /* 下行数据：阶段 3 只打印整行，不做 JSON 解析（页面的"控制"先不驱动硬件） */
      printf("[ML307] 收到下行主题数据（只打印，暂不解析）\r\n");
    }
    /* suback 等其它 URC 忽略 */
    return;
  }

  if (strncmp(line, "+MQTTSTATE:", 11U) == 0)
  {
    if (sscanf(line + 11, "%d", &n1) == 1)
    {
      printf("[ML307] MQTT 状态字 = %d\r\n", n1);
    }
    return;
  }

  /* 其余（+MATREADY、命令回显等）不处理 */
}

/**
  * 函    数：从 USART1 环形缓冲取字节，攒行并分发；顺带处理 '>' 提示符
  */
static void ml307_pump_rx(void)
{
  uint8_t  buf[64];
  uint16_t n;
  uint16_t i;
  char     ch;

  while ((n = Uart_Read(ML307_UART_CH, buf, (uint16_t)sizeof(buf))) > 0U)
  {
    for (i = 0U; i < n; i++)
    {
      ch = (char)buf[i];

      if (ch == '\r')
      {
        continue;
      }

      if (ch == '\n')
      {
        if (s_ml307.line_n > 0U)
        {
          s_ml307.line[s_ml307.line_n] = '\0';
          ml307_handle_line(s_ml307.line);
          s_ml307.line_n = 0U;
        }
        continue;
      }

      /* 发布提示符：单独一个 '>'，后面没有换行 */
      if (ch == '>')
      {
        if (s_ml307.pub == ML307_PUB_PROMPT)
        {
          ml307_send_raw((const uint8_t *)s_ml307.payload,
                         (uint16_t)strlen(s_ml307.payload));
          s_ml307.pub = ML307_PUB_WAIT_OK;
          s_ml307.t_pub = Board_Millis();
        }
        continue;
      }

      if (s_ml307.line_n < (ML307_LINE_MAX - 1U))
      {
        s_ml307.line[s_ml307.line_n++] = ch;
      }
      else
      {
        s_ml307.line_n = 0U;   /* 行太长，丢弃重来 */
      }
    }
  }
}

/* ================== 对外接口 ================== */

void Ml307_Init(void)
{
  memset(&s_ml307, 0, sizeof(s_ml307));
  s_ml307.st = ML307_ST_IDLE;
  s_ml307.pub = ML307_PUB_IDLE;
  s_ml307.csq = 99;
  s_ml307.t_enter = Board_Millis();
  s_ml307.t_state = Board_Millis();
  s_ml307.t_report = Board_Millis();

  Uart_FlushRx(ML307_UART_CH);

  printf("[ML307] 初始化：USART1(PA9/PA10) 115200，等模块上电 %u ms 后探活\r\n",
         (unsigned)ML307_BOOT_MS);
}

void Ml307_Task(void)
{
  ml307_pump_rx();

  /* 发布子状态超时 */
  if (s_ml307.pub == ML307_PUB_PROMPT)
  {
    if (Timer_Timeout(&s_ml307.t_pub, ML307_PUB_PROMPT_MS) != 0U)
    {
      ml307_pub_fail();
    }
  }
  else if (s_ml307.pub == ML307_PUB_WAIT_OK)
  {
    if (Timer_Timeout(&s_ml307.t_pub, ML307_PUB_OK_MS) != 0U)
    {
      ml307_pub_fail();
    }
  }

  switch (s_ml307.st)
  {
    case ML307_ST_IDLE:
      if (Timer_Timeout(&s_ml307.t_enter, ML307_BOOT_MS) != 0U)
      {
        ml307_enter(ML307_ST_PROBE);
      }
      break;

    case ML307_ST_PROBE:
      if (Timer_Timeout(&s_ml307.t_state, ML307_PROBE_MS) != 0U)
      {
        s_ml307.tries++;
        if (s_ml307.tries >= ML307_PROBE_TRIES)
        {
          ml307_enter(ML307_ST_FAIL);
        }
        else
        {
          ml307_send_line("AT");
        }
      }
      break;

    case ML307_ST_SIM:
    case ML307_ST_CFUN:
      if (Timer_Timeout(&s_ml307.t_state, ML307_AT_MS) != 0U)
      {
        ml307_enter(ML307_ST_FAIL);
      }
      break;

    case ML307_ST_CEREG:
      if (s_ml307.got_cereg)
      {
        ml307_enter(ML307_ST_PDP);
      }
      else if (Timer_Timeout(&s_ml307.t_enter, ML307_CEREG_TIMEOUT) != 0U)
      {
        ml307_enter(ML307_ST_FAIL);
      }
      else if (Timer_Timeout(&s_ml307.t_state, ML307_CEREG_MS) != 0U)
      {
        ml307_send_line("AT+CEREG?");
      }
      break;

    case ML307_ST_PDP:
      if (s_ml307.got_ip)
      {
        ml307_enter(ML307_ST_MQTT_CFG);
      }
      else if (Timer_Timeout(&s_ml307.t_enter, ML307_PDP_TIMEOUT) != 0U)
      {
        ml307_enter(ML307_ST_FAIL);
      }
      else
      {
        if ((s_ml307.pdp_dialed == false) &&
            (Timer_Timeout(&s_ml307.t_enter, ML307_PDP_DIAL_MS) != 0U))
        {
          s_ml307.pdp_dialed = true;
          ml307_send_line("AT+MIPCALL=1");   /* 有些固件不自动拨号 */
        }
        else if (Timer_Timeout(&s_ml307.t_state, ML307_PDP_MS) != 0U)
        {
          ml307_send_line("AT+MIPCALL?");
        }
      }
      break;

    case ML307_ST_MQTT_CFG:
    case ML307_ST_MQTT_SUB:
      if (Timer_Timeout(&s_ml307.t_state, ML307_AT_MS) != 0U)
      {
        ml307_enter(ML307_ST_FAIL);
      }
      break;

    case ML307_ST_MQTT_CONN:
      if (Timer_Timeout(&s_ml307.t_state, ML307_CONN_URC_MS) != 0U)
      {
        ml307_conn_retry();
      }
      break;

    case ML307_ST_READY:
      if ((s_ml307.pub == ML307_PUB_IDLE) &&
          (Timer_Expired(&s_ml307.t_report, ML307_REPORT_MS) != 0U))
      {
        ml307_start_publish();
      }
      break;

    case ML307_ST_FAIL:
      if (Timer_Timeout(&s_ml307.t_enter, ML307_FAIL_RETRY_MS) != 0U)
      {
        ml307_enter(ML307_ST_PROBE);
      }
      break;

    default:
      break;
  }
}

ml307_state_t Ml307_State(void)
{
  return s_ml307.st;
}

const char *Ml307_StateStr(void)
{
  switch (s_ml307.st)
  {
    case ML307_ST_IDLE:       return "IDLE(等模块上电)";
    case ML307_ST_PROBE:      return "PROBE(AT 探活)";
    case ML307_ST_SIM:        return "SIM(查卡)";
    case ML307_ST_CFUN:       return "CFUN(开射频)";
    case ML307_ST_CEREG:      return "CEREG(等注网)";
    case ML307_ST_PDP:        return "PDP(等 IP)";
    case ML307_ST_MQTT_CFG:   return "MQTT_CFG(参数)";
    case ML307_ST_MQTT_CONN:  return "MQTT_CONN(连服务器)";
    case ML307_ST_MQTT_SUB:   return "MQTT_SUB(订阅)";
    case ML307_ST_READY:      return "READY(已联网)";
    case ML307_ST_FAIL:       return "FAIL(查接线/供电)";
    default:                  return "?";
  }
}

bool Ml307_Ready(void)
{
  return (s_ml307.st == ML307_ST_READY);
}

uint32_t Ml307_OkCount(void)
{
  return s_ml307.ok_cnt;
}

uint32_t Ml307_ErrCount(void)
{
  return s_ml307.err_cnt;
}

uint32_t Ml307_PubCount(void)
{
  return s_ml307.pub_cnt;
}

void Ml307_PrintStat(void)
{
  printf("[ML307] 状态：%s\r\n", Ml307_StateStr());
  printf("[ML307] 服务器：%s:%u  client=[%s]\r\n",
         ML307_SERVER, (unsigned)ML307_PORT, ML307_CLIENT_ID);
  printf("[ML307] 上行主题=[%s] 完成 %lu 条，失败 %lu 条，重连 %lu 次\r\n",
         ML307_TOPIC_UP, (unsigned long)s_ml307.pub_cnt,
         (unsigned long)s_ml307.pub_err_cnt, (unsigned long)s_ml307.reconn_cnt);
  printf("[ML307] AT 行：OK=%lu ERROR=%lu  CSQ=%d\r\n",
         (unsigned long)s_ml307.ok_cnt, (unsigned long)s_ml307.err_cnt,
         (int)s_ml307.csq);

  if (s_ml307.st == ML307_ST_FAIL)
  {
    printf("[ML307] 排查：模块 3.8V 供电够不够 / PA9→RXD、PA10→TXD 交叉 / 共地 / 115200\r\n");
    printf("[ML307]       卡是否插好（AT+CPIN? 要回 READY）/ 信号 CSQ 别是 99\r\n");
  }
}

bool Ml307_PublishDemo(void)
{
  if ((s_ml307.st != ML307_ST_READY) || (s_ml307.pub != ML307_PUB_IDLE))
  {
    return false;
  }
  ml307_start_publish();
  return (s_ml307.pub != ML307_PUB_IDLE);
}

uint16_t Ml307_SendLine(const char *s)
{
  if ((s == NULL) || (s[0] == '\0'))
  {
    return 0U;
  }
  ml307_send_line(s);
  return (uint16_t)strlen(s);
}