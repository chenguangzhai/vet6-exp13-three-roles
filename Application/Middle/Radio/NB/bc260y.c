/**
  * NB-IoT（移远 BC260Y）后端：AT 状态机 + QMT 系列 MQTT
  *
  * 串口：UART_4G = UART4(PC10/PC11) 115200（与 4G 共用，PB2 选通由 RadioLink 负责）。
  * 命令集：移远公开 AT 手册通用口径；无实物验证的条目均标「待实物核对」。
  *
  * 启动序列（每步等应答/URC，超时重试 3 次，失败进 ERROR 等 5s 重来）：
  *   ATE0 → AT → AT+CGMR → AT+CPIN? → AT+CSQ → AT+CEREG? → AT+CGATT?
  *   → AT+QICSGP → AT+QIACT → AT+CGPADDR → AT+QMTOPEN → AT+QMTCONN → AT+QMTSUB → READY
  *
  * 发布两步：AT+QMTPUB=0,0,0,0,"<pub_topic>" → 等 '>' → 发 payload(+0x1A) → 等 +QMTPUB: 0,0,0
  * 下行 URC：+QMTRECV: 0,<msgid>,"<topic>",<len>,"<payload>"
  */
#include "bc260y.h"
#include "board.h"       /* Board_Millis / Timer_Expired */

#include <stdio.h>
#include <stdlib.h>
#include <string.h>

/* ================== 内部上限 ================== */
#define NB_CMD_MAX              192U   /* 单条 AT 指令缓冲 */
#define NB_LINE_MAX             640U   /* 一行 URC 上限：256B payload 转义后 + 前缀 */
#define NB_TX_CHUNK              16U   /* 发送分片，16B@115200 ≈ 1.4ms */
#define NB_RETRY_MAX              3U   /* 每步最多试 3 次 */
#define NB_PUB_END             0x1AU   /* 发布结束符 Ctrl-Z */

/* 发布结束方式：0 = payload 后补 0x1A（手册常见口径）
                 1 = 不补结束符，正文发完直接等 +QMTPUB: 0,0,0（部分固件口径）
   两种都留分支，现场按模块实际行为改这一个宏即可。 */
#define NB_PUB_END_MODE           0

/* ================== 超时与间隔（毫秒）================== */
#define NB_BOOT_MS              500U   /* 模块复位完再等 500ms */
#define NB_ACK_TIMEOUT_MS      3000U   /* 单条 AT 等 OK 的上限 */
#define NB_NET_TIMEOUT_MS     20000U   /* 注网（CEREG/CGATT）单次尝试上限 */
#define NB_OPEN_TIMEOUT_MS    15000U   /* QIACT / QMTOPEN 上限 */
#define NB_CONN_TIMEOUT_MS    15000U   /* QMTCONN 上限 */
#define NB_SUB_TIMEOUT_MS     10000U   /* QMTSUB 上限 */
#define NB_POLL_MS             1000U   /* 注网轮询间隔 */
#define NB_PUB_PROMPT_MS       1000U   /* 等 '>' 的上限 */
#define NB_PUB_RESULT_MS       5000U   /* 等 +QMTPUB 结果的上限 */
#define NB_PUB_FAIL_MAX           3U   /* 发布连续失败几次判链路坏 */

/* 日志统一出口：只走调试串口 */
#define NB_LOG(...)             Uart_Printf(UART_Debug, __VA_ARGS__)

/* 前缀断言：只对字面量用，sizeof 拿长度省得手数 */
#define NB_PREFIX_IS(buf, lit)  (strncmp((buf), (lit), sizeof(lit) - 1U) == 0)

/* ================== 状态与步骤 ================== */
typedef enum
{
    NB_ST_IDLE = 0,     /* 上电等 500ms */
    NB_ST_RUN,          /* 逐步握手 */
    NB_ST_READY,        /* MQTT 就绪，可发布 */
    NB_ST_ERROR         /* 失败，等 5s 重来 */
} nb_state_t;

typedef enum
{
    NB_STEP_ATE0 = 0,   /* 关回显 */
    NB_STEP_AT,         /* 探活 */
    NB_STEP_CGMR,       /* 固件版本 */
    NB_STEP_CPIN,       /* SIM 卡就绪 */
    NB_STEP_CSQ,        /* 信号强度 */
    NB_STEP_CEREG,      /* 注网状态 */
    NB_STEP_CGATT,      /* GPRS 附着 */
    NB_STEP_QICSGP,     /* APN 配置 */
    NB_STEP_QIACT,      /* 激活 PDP */
    NB_STEP_CGPADDR,    /* 取本地 IP */
    NB_STEP_MTOPEN,     /* 开 MQTT 会话 */
    NB_STEP_MTCONN,     /* 连服务器 */
    NB_STEP_MTSUB,      /* 订阅下行 */
    NB_STEP_NUM
} nb_step_t;

/* 发布子状态：IDLE → 等 '>' → 分片发字节 → 等 +QMTPUB: 0,0,0 */
typedef enum
{
    NB_PUB_IDLE = 0,
    NB_PUB_WAIT_PROMPT,
    NB_PUB_SENDING,
    NB_PUB_WAIT_RESULT
} nb_pub_state_t;

/* 发布子状态的事件（纯逻辑，自检直接喂事件验迁移） */
typedef enum
{
    NB_EV_NONE = 0,
    NB_EV_PROMPT,   /* 收到 '>' */
    NB_EV_TX_DONE,  /* payload(+0x1A) 已吐完 */
    NB_EV_ACK_OK,   /* +QMTPUB: 0,0,0 或 OK */
    NB_EV_ACK_ERR,  /* +QMTPUB: 0,0,<非0> 或 ERROR */
    NB_EV_TIMEOUT   /* 该步超时 */
} nb_pub_ev_t;

/* ================== 模块内状态 ================== */
static struct
{
    nb_state_t st;              /* 主状态机 */
    nb_step_t  step;            /* RUN 下当前步骤 */
    nb_pub_state_t pub;         /* 发布子状态 */

    uint32_t t_enter;           /* 进入当前状态的时刻 */
    uint32_t t_step;            /* 本步命令发出的时刻 */
    uint32_t t_poll;            /* 本步最近一次轮询的时刻 */
    uint32_t t_pub;             /* 发布子状态切换的时刻 */

    bool sent;                  /* 本步命令已排进发送缓冲 */
    bool got_ok;                /* 收到 OK 行 */
    bool got_err;               /* 收到 ERROR / +CME ERROR 行 */

    bool f_cpin;                /* +CPIN: READY */
    bool f_csq;                 /* +CSQ 已解析 */
    bool f_cereg;               /* 注网成功（stat 1 或 5）*/
    bool f_cgatt;               /* +CGATT: 1 */
    bool f_ip;                  /* 取到本地 IP */
    bool f_mtopen;              /* +QMTOPEN: 0,0 */
    bool f_mtconn;              /* +QMTCONN: 0,0,0 */
    bool f_mtsub;               /* +QMTSUB 结果 0 */

    bool prompt_seen;           /* 本包收到 '>' */
    bool pub_ack_seen;          /* 本包收到发布结果 */
    bool pub_ack_ok;            /* 上述结果是否成功 */
    bool pub_staged;            /* 最后一片(+结束符)已排入发送缓冲 */

    uint8_t retry;              /* 当前步骤已重试次数 */
    uint8_t pub_fail_streak;    /* 发布连续失败次数 */

    uint16_t pub_off;           /* SENDING 已排入的 payload 偏移 */

    int csq;                    /* 信号 0..31；-1 = 未知 */

    char tx[NB_CMD_MAX + 8];    /* 发送缓冲（分片吐）*/
    uint16_t tx_len;
    uint16_t tx_off;

    uint8_t q[NB_PUB_DEPTH][NB_FRAME_MAX]; /* 发送队列 */
    uint16_t q_len[NB_PUB_DEPTH];
    uint8_t q_head;
    uint8_t q_tail;
    uint8_t q_cnt;

    char line[NB_LINE_MAX];     /* 行缓冲：\r\n 断行 */
    uint16_t line_len;
    bool line_ovf;

    char rx[NB_RX_MAX];         /* 解析出的下行 payload */
    char rev[32];               /* 固件版本 */
    char ip[24];                /* 本地 IP */
    char info[96];              /* Nb_Info 内容 */

    uint32_t at_ok;             /* OK 行计数（诊断）*/
    uint32_t at_err;            /* ERROR 行计数（诊断）*/
    uint32_t pub_ok;            /* 发布成功条数 */
    uint32_t pub_err;           /* 发布失败条数 */

    void (*cb)(const uint8_t *data, uint16_t len); /* 下行回调 */
} s_nb;

/* 自检用的超长行缓冲（避免吃主栈）*/
static char s_self_line[400];

/* 前置声明 */
static void nb_dispatch_line(const char *line);
static void nb_goto_error(const char *why);
static void nb_pub_service(void);

/* ================== 小工具 ================== */
static uint32_t nb_elapsed(uint32_t since)
{
    return (uint32_t)(Board_Millis() - since);
}

/**
  * 函    数：发送缓冲是否已吐空
  */
static bool nb_tx_idle(void)
{
    return (s_nb.tx_off >= s_nb.tx_len);
}

/**
  * 函    数：把一条 AT 指令排进发送缓冲（不直接写串口）
  * 参    数：text 指令文本（含 CRLF）
  * 返 回 值：true = 已排入；false = 缓冲还有没吐完的字节 / 参数非法
  */
static bool nb_send(const char *text)
{
    size_t len;

    if ((text == NULL) || (text[0] == '\0') || !nb_tx_idle())
    {
        return false;
    }
    len = strlen(text);
    if (len > sizeof(s_nb.tx))
    {
        return false;
    }
    memcpy(s_nb.tx, text, len);
    s_nb.tx_len = (uint16_t)len;
    s_nb.tx_off = 0U;
    return true;
}

/**
  * 函    数：发送缓冲泵：每轮最多吐 16 字节
  */
static void nb_tx_service(void)
{
    uint16_t remain;
    uint16_t chunk;

    if (nb_tx_idle())
    {
        return;
    }
    remain = (uint16_t)(s_nb.tx_len - s_nb.tx_off);
    chunk = (remain > NB_TX_CHUNK) ? NB_TX_CHUNK : remain;
    Uart_Write(NB_UART_CH, (const uint8_t *)&s_nb.tx[s_nb.tx_off], chunk);
    s_nb.tx_off = (uint16_t)(s_nb.tx_off + chunk);
    if (s_nb.tx_off >= s_nb.tx_len)
    {
        s_nb.tx_len = 0U;
        s_nb.tx_off = 0U;
    }
}

/**
  * 函    数：清掉所有「本步响应」标志
  */
static void nb_clear_flags(void)
{
    s_nb.got_ok = false;
    s_nb.got_err = false;
    s_nb.f_cpin = false;
    s_nb.f_csq = false;
    s_nb.f_cereg = false;
    s_nb.f_cgatt = false;
    s_nb.f_ip = false;
    s_nb.f_mtopen = false;
    s_nb.f_mtconn = false;
    s_nb.f_mtsub = false;
}

/**
  * 函    数：刷新 Nb_Info 文本（固件版本 / 信号 / IP）
  */
static void nb_info_refresh(void)
{
    snprintf(s_nb.info, sizeof(s_nb.info), "rev=%s csq=%d ip=%s",
             (s_nb.rev[0] != '\0') ? s_nb.rev : "?",
             s_nb.csq, s_nb.ip);
}

/* ================== 纯逻辑：AT 组包（不碰串口）================== */
/**
  * 函    数：组 APN 配置指令
  * 参    数：out/cap 输出缓冲
  * 返 回 值：写入长度（含 CRLF）；0 = 放不下
  */
static uint16_t nb_build_icsgp(char *out, uint16_t cap)
{
    int n;

    if ((out == NULL) || (cap == 0U))
    {
        return 0U;
    }
    /* 待实物核对：contextid=1、type=1(IP)、APN、用户名/密码空、鉴权 1 */
    n = snprintf(out, (size_t)cap, "AT+QICSGP=1,1,\"%s\",\"\",\"\",1\r\n", NB_APN);
    if ((n <= 0) || ((uint16_t)n >= cap))
    {
        return 0U;
    }
    return (uint16_t)n;
}

/**
  * 函    数：组开 MQTT 会话指令
  * 参    数：out/cap 输出缓冲
  * 返 回 值：写入长度（含 CRLF）；0 = 放不下
  */
static uint16_t nb_build_open(char *out, uint16_t cap)
{
    int n;

    if ((out == NULL) || (cap == 0U))
    {
        return 0U;
    }
    /* 待实物核对：端口不带引号 */
    n = snprintf(out, (size_t)cap, "AT+QMTOPEN=0,\"%s\",%s\r\n",
                 NB_MQTT_HOST, NB_MQTT_PORT);
    if ((n <= 0) || ((uint16_t)n >= cap))
    {
        return 0U;
    }
    return (uint16_t)n;
}

/**
  * 函    数：组连服务器指令
  * 参    数：out/cap 输出缓冲
  * 返 回 值：写入长度（含 CRLF）；0 = 放不下
  */
static uint16_t nb_build_conn(char *out, uint16_t cap)
{
    int n;

    if ((out == NULL) || (cap == 0U))
    {
        return 0U;
    }
    /* 待实物核对：clientid / user / pass 三元组顺序 */
    n = snprintf(out, (size_t)cap, "AT+QMTCONN=0,\"%s\",\"%s\",\"%s\"\r\n",
                 NB_MQTT_CLIENT_ID, NB_MQTT_USER, NB_MQTT_PASS);
    if ((n <= 0) || ((uint16_t)n >= cap))
    {
        return 0U;
    }
    return (uint16_t)n;
}

/**
  * 函    数：组订阅指令
  * 参    数：out/cap 输出缓冲
  * 返 回 值：写入长度（含 CRLF）；0 = 放不下
  */
static uint16_t nb_build_sub(char *out, uint16_t cap)
{
    int n;

    if ((out == NULL) || (cap == 0U))
    {
        return 0U;
    }
    /* 待实物核对：msgid=1、QoS=1（任务书口径）*/
    n = snprintf(out, (size_t)cap, "AT+QMTSUB=0,1,\"%s\",1\r\n", NB_MQTT_SUB_TOPIC);
    if ((n <= 0) || ((uint16_t)n >= cap))
    {
        return 0U;
    }
    return (uint16_t)n;
}

/**
  * 函    数：组发布指令（两步发布的第一步，只带主题）
  * 参    数：out/cap 输出缓冲
  * 返 回 值：写入长度（含 CRLF）；0 = 放不下
  */
static uint16_t nb_build_pub(char *out, uint16_t cap)
{
    int n;

    if ((out == NULL) || (cap == 0U))
    {
        return 0U;
    }
    /* 待实物核对：qos=0、retain=0、dup=0，payload 等 '>' 后单独发 */
    n = snprintf(out, (size_t)cap, "AT+QMTPUB=0,0,0,0,\"%s\"\r\n", NB_MQTT_PUB_TOPIC);
    if ((n <= 0) || ((uint16_t)n >= cap))
    {
        return 0U;
    }
    return (uint16_t)n;
}

/**
  * 函    数：组一条上行 JSON（自检用，不参与状态机）
  * 参    数：out/cap 输出；csq 信号；ip 本地 IP
  * 返 回 值：写入长度；0 = 放不下
  */
static uint16_t nb_build_json(char *out, uint16_t cap, int csq, const char *ip)
{
    int n;

    if ((out == NULL) || (cap == 0U))
    {
        return 0U;
    }
    n = snprintf(out, (size_t)cap, "{\"csq\":%d,\"ip\":\"%s\"}",
                 csq, (ip != NULL) ? ip : "");
    if ((n <= 0) || ((uint16_t)n >= cap))
    {
        return 0U;
    }
    return (uint16_t)n;
}

/**
  * 函    数：上行帧长度是否合法
  * 参    数：len 字节数
  * 返 回 值：true = 1..NB_FRAME_MAX
  */
static bool nb_len_ok(uint16_t len)
{
    return (len > 0U) && (len <= (uint16_t)NB_FRAME_MAX);
}

/* ================== 纯逻辑：应答/URC 解析 ================== */
/**
  * 函    数：把逗号分隔的整数列表读进数组
  * 参    数：p 起点；v 输出；maxn 最多几个
  * 返 回 值：读到几个（0 = 没有数字）
  */
static int nb_parse_int_list(const char *p, int *v, int maxn)
{
    int n = 0;

    if ((p == NULL) || (v == NULL) || (maxn <= 0))
    {
        return 0;
    }
    while (n < maxn)
    {
        while ((*p == ' ') || (*p == ','))
        {
            p++;
        }
        if ((*p == '\0') || (*p == '"'))
        {
            break;
        }
        if (((*p < '0') || (*p > '9')) && (*p != '-'))
        {
            break;
        }
        v[n] = atoi(p);
        n++;
        while ((*p != '\0') && (*p != ','))
        {
            p++;
        }
        if (*p == '\0')
        {
            break;
        }
    }
    return n;
}

/**
  * 函    数：payload 转义还原（\" \\ \/ \n \r \t）
  * 参    数：src/src_len 原始片段；out/cap 输出
  * 返 回 值：输出字节数（不含 NUL）；<0 = 参数错或放不下
  */
static int nb_unescape(const char *src, uint16_t src_len, char *out, uint16_t cap)
{
    uint16_t i = 0U;
    uint16_t o = 0U;
    char c;

    if ((src == NULL) || (out == NULL) || (cap == 0U))
    {
        return -1;
    }
    while (i < src_len)
    {
        c = src[i];
        i++;
        if ((c == '\\') && (i < src_len))
        {
            char e = src[i];

            i++;
            switch (e)
            {
            case '"':  c = '"';  break;
            case '\\': c = '\\'; break;
            case '/':  c = '/';  break;
            case 'n':  c = '\n'; break;
            case 'r':  c = '\r'; break;
            case 't':  c = '\t'; break;
            default:   c = e;    break; /* 未知转义：原样保留 */
            }
        }
        if ((uint16_t)(o + 1U) >= cap)
        {
            return -2; /* 放不下（留 NUL 余量）*/
        }
        out[o] = c;
        o++;
    }
    out[o] = '\0';
    return (int)o;
}

/**
  * 函    数：解析一行 +QMTRECV，取出并还原 payload
  * 格    式：+QMTRECV: 0,<msgid>,"<topic>",<len>,"<payload>"
  *           兼容省略主题/省略长度的固件变体：末段引号内容才是 payload
  * 返 回 值：payload 字节数（>=0）；<0 = 不是这行/解析失败/放不下
  */
static int nb_parse_qmtrecv(const char *line, char *out, uint16_t cap)
{
    const char *p;
    const char *q1;
    const char *q1e;
    const char *end;

    if ((line == NULL) || (out == NULL) || (cap == 0U))
    {
        return -1;
    }
    if (strncmp(line, "+QMTRECV:", 9U) != 0)
    {
        return -2;
    }
    q1 = strchr(line + 9, '"');
    if (q1 == NULL)
    {
        return -3;
    }
    q1++;
    q1e = strchr(q1, '"');
    if (q1e == NULL)
    {
        return -4;
    }

    /* 主题段结束后应紧跟「,<len>,」再接引号；对不上就说明这段本身就是 payload */
    p = q1e + 1;
    while (*p == ' ')
    {
        p++;
    }
    if (*p == ',')
    {
        p++;
        while ((*p == ' ') || ((*p >= '0') && (*p <= '9')))
        {
            p++;
        }
        if (*p == ',')
        {
            p++;
            while (*p == ' ')
            {
                p++;
            }
        }
        if (*p == '"')
        {
            p++;
            end = strrchr(p, '"');
            if ((end == NULL) || (end <= p))
            {
                return -5;
            }
            return nb_unescape(p, (uint16_t)(end - p), out, cap);
        }
    }

    /* 无主题：从第一个引号到最后一行内引号整段都是 payload */
    end = strrchr(q1, '"');
    if ((end == NULL) || (end <= q1))
    {
        return -5;
    }
    return nb_unescape(q1, (uint16_t)(end - q1), out, cap);
}

/**
  * 函    数：解析 +CSQ 的 rssi
  * 参    数：line 整行；rssi 输出 0..31 或 -1
  * 返 回 值：0 = 解析成功
  */
static int nb_parse_csq(const char *line, int *rssi)
{
    int v[2];
    int n;

    if ((line == NULL) || (rssi == NULL))
    {
        return -1;
    }
    if (!NB_PREFIX_IS(line, "+CSQ:"))
    {
        return -2;
    }
    n = nb_parse_int_list(line + 5, v, 2);
    if (n < 1)
    {
        return -3;
    }
    *rssi = (v[0] == 99) ? -1 : v[0]; /* 99 = 未知 */
    return 0;
}

/**
  * 函    数：解析 +CEREG 的注网状态
  * 参    数：line 整行；stat 输出
  * 返 回 值：0 = 解析成功
  * 说    明：查询回 "+CEREG: 0,<stat>"，URC 只回 "+CEREG: <stat>"
  */
static int nb_parse_cereg(const char *line, int *stat)
{
    int v[6];
    int n;

    if ((line == NULL) || (stat == NULL))
    {
        return -1;
    }
    if (!NB_PREFIX_IS(line, "+CEREG:"))
    {
        return -2;
    }
    n = nb_parse_int_list(line + 7, v, 6);
    if (n < 1)
    {
        return -3;
    }
    *stat = (n >= 2) ? v[1] : v[0];
    return 0;
}

/**
  * 函    数：解析 +CGPADDR 里的 IP 字符串
  * 参    数：line 整行；out/cap 输出
  * 返 回 值：写入长度；<0 = 失败
  */
static int nb_parse_cgpaddr(const char *line, char *out, uint16_t cap)
{
    const char *p;
    const char *q;
    size_t len;

    if ((line == NULL) || (out == NULL) || (cap == 0U))
    {
        return -1;
    }
    if (!NB_PREFIX_IS(line, "+CGPADDR:"))
    {
        return -2;
    }
    p = strchr(line, '"');
    if (p == NULL)
    {
        return -3;
    }
    p++;
    q = strchr(p, '"');
    if (q == NULL)
    {
        return -4;
    }
    len = (size_t)(q - p);
    if ((len == 0U) || (len >= (size_t)cap))
    {
        return -5;
    }
    memcpy(out, p, len);
    out[len] = '\0';
    return (int)len;
}

/* ================== 发布子状态迁移表 ================== */
/**
  * 函    数：发布子状态迁移（真实状态机与自检共用一张表）
  * 参    数：cur 当前子状态；ev 事件
  * 返 回 值：下一子状态
  */
static nb_pub_state_t nb_pub_next(nb_pub_state_t cur, nb_pub_ev_t ev)
{
    switch (cur)
    {
    case NB_PUB_WAIT_PROMPT:
        if (ev == NB_EV_PROMPT)
        {
            return NB_PUB_SENDING;
        }
        if (ev == NB_EV_TIMEOUT)
        {
            return NB_PUB_IDLE;
        }
        return cur; /* 乱序事件不许推状态 */

    case NB_PUB_SENDING:
        if (ev == NB_EV_TX_DONE)
        {
            return NB_PUB_WAIT_RESULT;
        }
        if (ev == NB_EV_TIMEOUT)
        {
            return NB_PUB_IDLE;
        }
        return cur;

    case NB_PUB_WAIT_RESULT:
        if ((ev == NB_EV_ACK_OK) || (ev == NB_EV_ACK_ERR) || (ev == NB_EV_TIMEOUT))
        {
            return NB_PUB_IDLE;
        }
        return cur;

    case NB_PUB_IDLE:
    default:
        return NB_PUB_IDLE;
    }
}

/* ================== 队列 ================== */
/**
  * 函    数：发布队列出队一格
  */
static void nb_q_pop(void)
{
    if (s_nb.q_cnt == 0U)
    {
        return;
    }
    s_nb.q_head = (uint8_t)((s_nb.q_head + 1U) % NB_PUB_DEPTH);
    s_nb.q_cnt--;
}

/**
  * 函    数：清发布子状态与队列
  */
static void nb_reset_pub(void)
{
    s_nb.pub = NB_PUB_IDLE;
    s_nb.pub_off = 0U;
    s_nb.pub_staged = false;
    s_nb.prompt_seen = false;
    s_nb.pub_ack_seen = false;
    s_nb.pub_ack_ok = false;
    s_nb.q_head = 0U;
    s_nb.q_tail = 0U;
    s_nb.q_cnt = 0U;
}

/* ================== 状态切换 ================== */
/**
  * 函    数：进入主状态（清本步响应标志）
  * 参    数：st 目标状态
  */
static void nb_enter(nb_state_t st)
{
    s_nb.st = st;
    s_nb.t_enter = Board_Millis();
    s_nb.sent = false;
    nb_clear_flags();
    s_nb.prompt_seen = false;
    s_nb.pub_ack_seen = false;
    if ((st == NB_ST_RUN) || (st == NB_ST_ERROR))
    {
        /* 握手/判死时清残留字节，免得旧 OK、旧 URC 被当成本步应答 */
        Uart_FlushRx(NB_UART_CH);
        s_nb.line_len = 0U;
        s_nb.line_ovf = false;
    }
}

/**
  * 函    数：从 ATE0 重新开始整条握手
  */
static void nb_begin(void)
{
    s_nb.retry = 0U;
    s_nb.pub_fail_streak = 0U;
    s_nb.step = NB_STEP_ATE0;
    nb_enter(NB_ST_RUN);
}

/**
  * 函    数：失败统一入口：尽力关会话、清队列、等 5s 从 ATE0 重来
  * 参    数：why 原因串
  */
static void nb_goto_error(const char *why)
{
    static const char close_cmd[] = "AT+QMTCLOSE=0\r\n";
    uint16_t i;
    uint16_t off = 0U;
    bool end_sent = false;
    bool need_end;

    if (s_nb.st == NB_ST_ERROR)
    {
        return;
    }
    NB_LOG("[NB] 进入 ERROR（%s），%u ms 后重连；AT ok=%u err=%u\r\n",
           (why != NULL) ? why : "?", (unsigned)NB_RECONNECT_MS,
           (unsigned)s_nb.at_ok, (unsigned)s_nb.at_err);

    /* 发送缓冲里可能还压着半包 payload：没发 0x1A 就补一个，
       否则模块停在「等数据」状态，后面所有 AT 都会被当 payload 吃掉 */
    for (i = 0U; i < s_nb.tx_off; i++)
    {
        if (s_nb.tx[i] == (char)NB_PUB_END)
        {
            end_sent = true;
        }
    }
    need_end = ((s_nb.pub == NB_PUB_SENDING) || (s_nb.pub == NB_PUB_WAIT_PROMPT)) &&
               !end_sent;

    s_nb.tx_len = 0U;
    s_nb.tx_off = 0U;
    if (need_end)
    {
        s_nb.tx[off] = (char)NB_PUB_END;
        off++;
        s_nb.tx[off] = '\r'; /* 把可能被截断的半行命令收尾 */
        off++;
        s_nb.tx[off] = '\n';
        off++;
    }
    for (i = 0U; i < (uint16_t)(sizeof(close_cmd) - 1U); i++)
    {
        s_nb.tx[off] = close_cmd[i];
        off++;
    }
    s_nb.tx_len = off;

    if (s_nb.pub != NB_PUB_IDLE)
    {
        s_nb.pub_err++; /* 在飞的那包记失败 */
    }
    nb_reset_pub();
    s_nb.retry = 0U;
    s_nb.pub_fail_streak = 0U;
    nb_enter(NB_ST_ERROR);
}

/* ================== 收字节 / 拆行 ================== */
/**
  * 函    数：把行缓冲里的一行交出去
  */
static void nb_line_flush(void)
{
    s_nb.line[s_nb.line_len] = '\0';
    if (s_nb.line_ovf)
    {
        NB_LOG("[NB] 收到超长行（>%u 字节），已丢弃\r\n", (unsigned)(NB_LINE_MAX - 1U));
        s_nb.line_ovf = false;
    }
    else if (s_nb.line_len > 0U)
    {
        nb_dispatch_line(s_nb.line);
    }
    s_nb.line_len = 0U;
}

/**
  * 函    数：从 UART4 取字节，按 \r\n 断行；'>' 单独截住当发布提示符
  */
static void nb_pump_rx(void)
{
    uint8_t buf[64];
    uint16_t n;
    uint16_t i;
    uint8_t rounds = 0U;
    char c;

    /* 每轮最多读 4×64 = 256 字节：够一条 URC，又不拖长主循环 */
    while (rounds < 4U)
    {
        n = Uart_Read(NB_UART_CH, buf, (uint16_t)sizeof(buf));
        if (n == 0U)
        {
            break;
        }
        for (i = 0U; i < n; i++)
        {
            c = (char)buf[i];
            if (c == '>')
            {
                if (s_nb.pub == NB_PUB_WAIT_PROMPT)
                {
                    s_nb.prompt_seen = true;
                }
                continue;
            }
            if ((c == '\r') || (c == '\n'))
            {
                if (c == '\n')
                {
                    nb_line_flush();
                }
                continue;
            }
            if (s_nb.line_len < (uint16_t)(NB_LINE_MAX - 1U))
            {
                s_nb.line[s_nb.line_len] = c;
                s_nb.line_len++;
            }
            else
            {
                s_nb.line_ovf = true;
            }
        }
        rounds++;
    }
}

/* ================== 行分发：认应答 / URC ================== */
/**
  * 函    数：处理一行 AT 应答或 URC
  * 参    数：line 整行（NUL 结尾，已去 CRLF）
  */
static void nb_dispatch_line(const char *line)
{
    int v[6];
    int n;

    if (line[0] == '\0')
    {
        return;
    }

    /* ---------- 下行数据 URC ---------- */
    if (NB_PREFIX_IS(line, "+QMTRECV:"))
    {
        int r = nb_parse_qmtrecv(line, s_nb.rx, (uint16_t)sizeof(s_nb.rx));

        if (r < 0)
        {
            NB_LOG("[NB] 下行解析失败(%d)\r\n", r);
            return;
        }
        /* 日志只截 64 字节：整条 256B 打到 115200 要 20 多毫秒 */
        NB_LOG("[NB] 下行 %d 字节：%.64s\r\n", r, s_nb.rx);
        if (s_nb.cb != NULL)
        {
            s_nb.cb((const uint8_t *)s_nb.rx, (uint16_t)r);
        }
        return;
    }

    /* ---------- 链路被服务器关闭 ---------- */
    if (NB_PREFIX_IS(line, "+QMTSTAT:"))
    {
        n = nb_parse_int_list(line + 9, v, 2);
        if ((n >= 2) && (v[1] != 0) && (s_nb.st == NB_ST_READY))
        {
            NB_LOG("[NB] 链路被关闭（+QMTSTAT %d,%d）\r\n", v[0], v[1]);
            nb_goto_error("QMTSTAT");
        }
        return;
    }

    /* ---------- 固件版本回读（AT+CGMR 的响应就是裸字符串）---------- */
    if ((s_nb.st == NB_ST_RUN) && (s_nb.step == NB_STEP_CGMR) &&
        (line[0] != '+') && (strcmp(line, "OK") != 0) && (strcmp(line, "ERROR") != 0))
    {
        if (s_nb.rev[0] == '\0')
        {
            snprintf(s_nb.rev, sizeof(s_nb.rev), "%s", line);
            nb_info_refresh();
            NB_LOG("[NB] 固件版本：%s\r\n", s_nb.rev);
        }
        return;
    }

    /* ---------- SIM 卡 ---------- */
    if (NB_PREFIX_IS(line, "+CPIN:"))
    {
        if (strstr(line + 6, "READY") != NULL)
        {
            s_nb.f_cpin = true;
        }
        else
        {
            NB_LOG("[NB] SIM 未就绪：%s\r\n", line);
        }
        return;
    }

    /* ---------- 信号强度 ---------- */
    if (NB_PREFIX_IS(line, "+CSQ:"))
    {
        int rssi = -1;

        if (nb_parse_csq(line, &rssi) == 0)
        {
            s_nb.csq = rssi;
            s_nb.f_csq = true;
            nb_info_refresh();
        }
        return;
    }

    /* ---------- 注网状态 ---------- */
    if (NB_PREFIX_IS(line, "+CEREG:"))
    {
        int stat = 0;

        if (nb_parse_cereg(line, &stat) == 0)
        {
            if ((stat == 1) || (stat == 5))
            {
                s_nb.f_cereg = true;
            }
            else
            {
                NB_LOG("[NB] 注网中：stat=%d\r\n", stat);
            }
        }
        return;
    }

    /* ---------- GPRS 附着 ---------- */
    if (NB_PREFIX_IS(line, "+CGATT:"))
    {
        n = nb_parse_int_list(line + 7, v, 1);
        if ((n >= 1) && (v[0] == 1))
        {
            s_nb.f_cgatt = true;
        }
        return;
    }

    /* ---------- 本地 IP ---------- */
    if (NB_PREFIX_IS(line, "+CGPADDR:"))
    {
        if (nb_parse_cgpaddr(line, s_nb.ip, (uint16_t)sizeof(s_nb.ip)) > 0)
        {
            s_nb.f_ip = true;
            nb_info_refresh();
            NB_LOG("[NB] 本地 IP：%s\r\n", s_nb.ip);
        }
        return;
    }

    /* ---------- 开会话结果 ---------- */
    if (NB_PREFIX_IS(line, "+QMTOPEN:"))
    {
        if ((s_nb.st != NB_ST_RUN) || (s_nb.step != NB_STEP_MTOPEN))
        {
            return;
        }
        n = nb_parse_int_list(line + 9, v, 2);
        if (n >= 2)
        {
            if ((v[0] == 0) && (v[1] == 0))
            {
                s_nb.f_mtopen = true;
            }
            else
            {
                NB_LOG("[NB] QMTOPEN 失败（%d,%d）\r\n", v[0], v[1]);
                s_nb.got_err = true;
            }
        }
        return;
    }

    /* ---------- 连服务器结果 ---------- */
    if (NB_PREFIX_IS(line, "+QMTCONN:"))
    {
        if ((s_nb.st != NB_ST_RUN) || (s_nb.step != NB_STEP_MTCONN))
        {
            return;
        }
        n = nb_parse_int_list(line + 9, v, 3);
        if (n >= 2)
        {
            /* Quectel 手册里第 3 段 ret_code 是可选的：部分固件只回 "0,<result_code>"。
               原实现要求 n>=3 且 v[2]==0，这类固件会永远等不到成功 → 15s×3 后判死。 */
            if ((v[1] == 0) && ((n < 3) || (v[2] == 0)))
            {
                s_nb.f_mtconn = true;
            }
            else
            {
                NB_LOG("[NB] QMTCONN 失败（%d,%d）\r\n", v[1],
                       (n >= 3) ? v[2] : -1);
                s_nb.got_err = true;
            }
        }
        return;
    }

    /* ---------- 订阅结果 ---------- */
    if (NB_PREFIX_IS(line, "+QMTSUB:"))
    {
        if ((s_nb.st != NB_ST_RUN) || (s_nb.step != NB_STEP_MTSUB))
        {
            return;
        }
        /* 待实物核对：有的固件回 3 段 "0,1,0"，有的回 4 段 "0,1,0,1"，结果码都在第 3 段 */
        n = nb_parse_int_list(line + 8, v, 4);
        if (n >= 3)
        {
            if (v[2] == 0)
            {
                s_nb.f_mtsub = true;
            }
            else
            {
                NB_LOG("[NB] QMTSUB 失败（结果码 %d）\r\n", v[2]);
                s_nb.got_err = true;
            }
        }
        else if (n >= 1)
        {
            s_nb.f_mtsub = true; /* 字段不足时按成功处理，靠后面的发布验证 */
        }
        return;
    }

    /* ---------- 发布结果（第二步应答）---------- */
    if (NB_PREFIX_IS(line, "+QMTPUB:"))
    {
        /* 数据吐空后模块可能立刻回执，所以 SENDING 阶段也要收 */
        if (((s_nb.pub == NB_PUB_SENDING) || (s_nb.pub == NB_PUB_WAIT_RESULT)) &&
            (nb_parse_int_list(line + 8, v, 3) >= 3))
        {
            s_nb.pub_ack_seen = true;
            s_nb.pub_ack_ok = (v[2] == 0);
        }
        return;
    }

    /* ---------- 通用 OK / ERROR ---------- */
    if (strcmp(line, "OK") == 0)
    {
        s_nb.at_ok++;
        s_nb.got_ok = true;
        if (s_nb.pub == NB_PUB_WAIT_RESULT)
        {
            s_nb.pub_ack_seen = true;
            s_nb.pub_ack_ok = true;
        }
        return;
    }
    if ((strcmp(line, "ERROR") == 0) || NB_PREFIX_IS(line, "+CME ERROR") ||
        NB_PREFIX_IS(line, "+CMS ERROR"))
    {
        s_nb.at_err++;
        s_nb.got_err = true;
        if (s_nb.pub == NB_PUB_WAIT_RESULT)
        {
            s_nb.pub_ack_seen = true;
            s_nb.pub_ack_ok = false;
        }
        return;
    }

    /* 其余（RDY / +CFUN / +QMTCLOSE 等）不推动状态机 */
}

/* ================== 发布服务 ================== */
/**
  * 函    数：结束符字节数（0 = 该模式不发结束符）
  */
static uint16_t nb_end_len(void)
{
#if (NB_PUB_END_MODE == 0)
    return 1U;
#else
    return 0U;
#endif
}

/**
  * 函    数：在发送缓冲 off 处放结束符（按 NB_PUB_END_MODE 分支）
  * 参    数：off 已占字节数
  * 返 回 值：放置后的总字节数
  */
static uint16_t nb_end_at(uint16_t off)
{
#if (NB_PUB_END_MODE == 0)
    s_nb.tx[off] = (char)NB_PUB_END; /* 分支一：payload 后补 0x1A */
    return (uint16_t)(off + 1U);
#else
    /* 分支二：不补结束符，正文发完直接等 +QMTPUB: 0,0,0（待实物核对）*/
    (void)off;
    return 0U;
#endif
}

/**
  * 函    数：把下一片 payload 排进发送缓冲（最后一片连带结束符）
  * 返 回 值：true = 整包（含结束符）都已排入
  * 前    提：调用前 nb_tx_idle() 为真
  */
static bool nb_pub_stage_chunk(void)
{
    const uint8_t *p = s_nb.q[s_nb.q_head];
    uint16_t len = s_nb.q_len[s_nb.q_head];
    uint16_t remain;
    uint16_t chunk;

    if (s_nb.pub_off >= len)
    {
        s_nb.tx_len = nb_end_at(0U);
        s_nb.tx_off = 0U;
        return true;
    }
    remain = (uint16_t)(len - s_nb.pub_off);
    chunk = (remain > NB_TX_CHUNK) ? NB_TX_CHUNK : remain;
    memcpy(s_nb.tx, p + s_nb.pub_off, chunk);
    s_nb.pub_off = (uint16_t)(s_nb.pub_off + chunk);
    s_nb.tx_off = 0U;
    if (s_nb.pub_off >= len)
    {
        s_nb.tx_len = nb_end_at(chunk); /* 最后一片与结束符同包排 */
        return true;
    }
    s_nb.tx_len = chunk;
    return false;
}

/**
  * 函    数：起一包发布：只发主题，等 '>'
  */
static void nb_pub_start(void)
{
    char cmd[NB_CMD_MAX];
    uint16_t n;

    n = nb_build_pub(cmd, (uint16_t)sizeof(cmd));
    if (n == 0U)
    {
        s_nb.pub_err++;
        nb_q_pop();
        return;
    }
    if (!nb_tx_idle() || !nb_send(cmd))
    {
        return; /* 缓冲还被上一条占着，下一轮再起 */
    }
    s_nb.prompt_seen = false;
    s_nb.pub_ack_seen = false;
    s_nb.pub_ack_ok = false;
    s_nb.pub_off = 0U;
    s_nb.pub_staged = false;
    s_nb.t_pub = Board_Millis();
    s_nb.pub = NB_PUB_WAIT_PROMPT;
}

/**
  * 函    数：发布队列推动器（单飞：一包发完才下一包）
  */
static void nb_pub_service(void)
{
    uint32_t now = Board_Millis();
    nb_pub_ev_t ev = NB_EV_NONE;

    if (s_nb.pub == NB_PUB_IDLE)
    {
        if ((s_nb.st == NB_ST_READY) && (s_nb.q_cnt > 0U))
        {
            nb_pub_start();
        }
        return;
    }

    if (s_nb.pub == NB_PUB_WAIT_PROMPT)
    {
        if (s_nb.prompt_seen)
        {
            ev = NB_EV_PROMPT;
        }
        else if (nb_elapsed(s_nb.t_pub) >= NB_PUB_PROMPT_MS)
        {
            ev = NB_EV_TIMEOUT;
        }
    }
    else if (s_nb.pub == NB_PUB_SENDING)
    {
        if (s_nb.pub_staged)
        {
            if (nb_tx_idle())
            {
                ev = NB_EV_TX_DONE;
            }
        }
        else if (nb_tx_idle())
        {
            s_nb.pub_staged = nb_pub_stage_chunk();
        }
    }
    else /* NB_PUB_WAIT_RESULT */
    {
        if (s_nb.pub_ack_seen)
        {
            ev = (s_nb.pub_ack_ok) ? NB_EV_ACK_OK : NB_EV_ACK_ERR;
        }
        else if (nb_elapsed(s_nb.t_pub) >= NB_PUB_RESULT_MS)
        {
            ev = NB_EV_TIMEOUT;
        }
    }

    if (ev == NB_EV_NONE)
    {
        return;
    }

    s_nb.pub = nb_pub_next(s_nb.pub, ev);

    switch (ev)
    {
    case NB_EV_PROMPT:
        s_nb.pub_off = 0U;
        s_nb.pub_staged = false;
        s_nb.t_pub = now;
        break;

    case NB_EV_TX_DONE:
        /* 不清 pub_ack_seen：回执可能比状态迁移先到 */
        s_nb.t_pub = now;
        break;

    case NB_EV_ACK_OK:
        s_nb.pub_ok++;
        s_nb.pub_fail_streak = 0U;
        nb_q_pop();
        break;

    case NB_EV_ACK_ERR:
    case NB_EV_TIMEOUT:
        s_nb.pub_err++;
        s_nb.pub_fail_streak++;
        nb_q_pop();
        NB_LOG("[NB] 发布失败（%s），连续 %u 次\r\n",
               (ev == NB_EV_TIMEOUT) ? "超时" : "模块回错",
               (unsigned)s_nb.pub_fail_streak);
        if (s_nb.pub_fail_streak >= NB_PUB_FAIL_MAX)
        {
            nb_goto_error("发布连续失败");
        }
        break;

    default:
        break;
    }
}

/* ================== 步骤机 ================== */
/**
  * 函    数：本步超时上限
  * 参    数：st 步骤
  * 返 回 值：毫秒
  */
static uint32_t nb_step_timeout(nb_step_t st)
{
    switch (st)
    {
    case NB_STEP_CEREG:
    case NB_STEP_CGATT:
        return NB_NET_TIMEOUT_MS;
    case NB_STEP_QIACT:
    case NB_STEP_MTOPEN:
        return NB_OPEN_TIMEOUT_MS;
    case NB_STEP_MTCONN:
        return NB_CONN_TIMEOUT_MS;
    case NB_STEP_MTSUB:
        return NB_SUB_TIMEOUT_MS;
    default:
        return NB_ACK_TIMEOUT_MS;
    }
}

/**
  * 函    数：本步是否需要周期性重发查询
  */
static bool nb_step_polls(nb_step_t st)
{
    return (st == NB_STEP_CEREG) || (st == NB_STEP_CGATT);
}

/**
  * 函    数：本步是否已完成
  * 参    数：st 步骤
  * 返 回 值：true = 应答/URC 已到
  */
static bool nb_step_done(nb_step_t st)
{
    switch (st)
    {
    case NB_STEP_ATE0:
    case NB_STEP_AT:
    case NB_STEP_CGMR:
    case NB_STEP_QICSGP:
        return s_nb.got_ok;

    case NB_STEP_CPIN:
        return s_nb.f_cpin;

    case NB_STEP_CSQ:
        return s_nb.f_csq;

    case NB_STEP_CEREG:
        return s_nb.f_cereg;

    case NB_STEP_CGATT:
        return s_nb.f_cgatt;

    case NB_STEP_QIACT:
        /* 已激活时模块回 ERROR，视为通过 */
        return (s_nb.got_ok || s_nb.got_err);

    case NB_STEP_CGPADDR:
        return s_nb.f_ip;

    case NB_STEP_MTOPEN:
        return s_nb.f_mtopen;

    case NB_STEP_MTCONN:
        return s_nb.f_mtconn;

    case NB_STEP_MTSUB:
        return s_nb.f_mtsub;

    default:
        return false;
    }
}

/**
  * 函    数：本步是否已被模块判错
  */
static bool nb_step_bad(nb_step_t st)
{
    switch (st)
    {
    case NB_STEP_QIACT:
    case NB_STEP_CGPADDR:
        return false; /* 这两步的 ERROR 按「通过」处理 */

    default:
        return s_nb.got_err;
    }
}

/**
  * 函    数：发本步的命令
  * 参    数：st 步骤
  * 返 回 值：true = 已排入发送缓冲
  */
static bool nb_step_send(nb_step_t st)
{
    char cmd[NB_CMD_MAX];
    uint16_t n = 0U;
    bool ok = false;

    switch (st)
    {
    case NB_STEP_ATE0:
        ok = nb_send("ATE0\r\n");
        break;

    case NB_STEP_AT:
        ok = nb_send("AT\r\n");
        break;

    case NB_STEP_CGMR:
        ok = nb_send("AT+CGMR\r\n");
        break;

    case NB_STEP_CPIN:
        ok = nb_send("AT+CPIN?\r\n");
        break;

    case NB_STEP_CSQ:
        ok = nb_send("AT+CSQ\r\n");
        break;

    case NB_STEP_CEREG:
        ok = nb_send("AT+CEREG?\r\n"); /* 待实物核对 */
        break;

    case NB_STEP_CGATT:
        ok = nb_send("AT+CGATT?\r\n");
        break;

    case NB_STEP_QICSGP:
        n = nb_build_icsgp(cmd, (uint16_t)sizeof(cmd));
        ok = (n != 0U) && nb_send(cmd);
        break;

    case NB_STEP_QIACT:
        ok = nb_send("AT+QIACT=1\r\n"); /* 待实物核对：已激活时回 ERROR */
        break;

    case NB_STEP_CGPADDR:
        ok = nb_send("AT+CGPADDR=1\r\n"); /* 待实物核对：查询本地 IP */
        break;

    case NB_STEP_MTOPEN:
        n = nb_build_open(cmd, (uint16_t)sizeof(cmd));
        ok = (n != 0U) && nb_send(cmd);
        break;

    case NB_STEP_MTCONN:
        n = nb_build_conn(cmd, (uint16_t)sizeof(cmd));
        ok = (n != 0U) && nb_send(cmd);
        break;

    case NB_STEP_MTSUB:
        n = nb_build_sub(cmd, (uint16_t)sizeof(cmd));
        ok = (n != 0U) && nb_send(cmd);
        break;

    default:
        ok = false;
        break;
    }

    if (!ok)
    {
        return false;
    }
    s_nb.sent = true;
    s_nb.t_step = Board_Millis();
    s_nb.t_poll = s_nb.t_step;
    nb_clear_flags();
    return true;
}

/**
  * 函    数：本步失败：重试到上限就整条链路判死
  * 参    数：why 原因串
  */
static void nb_step_retry(const char *why)
{
    s_nb.retry++;
    if (s_nb.retry >= NB_RETRY_MAX)
    {
        nb_goto_error(why);
        return;
    }
    NB_LOG("[NB] %s（%s），第 %u 次重试\r\n",
           why, Nb_StateStr(), (unsigned)s_nb.retry);
    s_nb.sent = false;
    nb_clear_flags();
    s_nb.t_step = Board_Millis();
}

/**
  * 函    数：本步完成，进入下一步；全部完成则 READY
  */
static void nb_step_next(void)
{
    s_nb.retry = 0U;
    s_nb.sent = false;
    nb_clear_flags();

    if (s_nb.step == NB_STEP_MTSUB)
    {
        nb_enter(NB_ST_READY);
        nb_info_refresh();
        NB_LOG("[NB] MQTT 就绪：%s:%s 上行 %s\r\n",
               NB_MQTT_HOST, NB_MQTT_PORT, NB_MQTT_PUB_TOPIC);
        return;
    }
    s_nb.step = (nb_step_t)((int)s_nb.step + 1);
    s_nb.t_step = Board_Millis();
    s_nb.t_poll = s_nb.t_step;
}

/**
  * 函    数：RUN 状态下推进一格：发命令 → 等应答/URC → 超时重试
  */
static void nb_run(void)
{
    uint32_t now = Board_Millis();

    /* 轮询型步骤：到间隔就重发查询，但不重置本步超时预算。
       原来把 sent 清掉后让下面的通用路径重发，而 nb_step_send 会把 t_step
       刷新成当前时刻 —— 于是 CEREG/CGATT 的 20s 超时与 3 次重试永远等不到，
       无网/无卡时永久停在 cereg（模块回 +CEREG: 0,2 但不报 ERROR）。
       现在重发后把 t_step 恢复成进入本步时的值，超时预算照走。 */
    if (nb_step_polls(s_nb.step) && s_nb.sent && nb_tx_idle() &&
        ((uint32_t)(now - s_nb.t_poll) >= NB_POLL_MS))
    {
        uint32_t t_budget = s_nb.t_step;

        s_nb.t_poll = now;
        s_nb.sent = false;
        nb_clear_flags();
        (void)nb_step_send(s_nb.step);   /* 成功与否都还回预算，失败交给超时重试 */
        s_nb.t_step = t_budget;
        return;
    }

    if (!s_nb.sent)
    {
        if (!nb_tx_idle())
        {
            return;
        }
        if (!nb_step_send(s_nb.step))
        {
            nb_step_retry("指令组包失败");
        }
        return;
    }

    if (nb_step_done(s_nb.step))
    {
        nb_step_next();
        return;
    }
    if (nb_step_bad(s_nb.step))
    {
        nb_step_retry("模块回 ERROR");
        return;
    }
    if ((uint32_t)(now - s_nb.t_step) >= nb_step_timeout(s_nb.step))
    {
        if (s_nb.step == NB_STEP_CGPADDR)
        {
            nb_step_next(); /* IP 查询失败不影响连网 */
        }
        else
        {
            nb_step_retry("应答超时");
        }
    }
}

/**
  * 函    数：主状态机推进
  */
static void nb_task_state(void)
{
    switch (s_nb.st)
    {
    case NB_ST_IDLE:
        if (nb_elapsed(s_nb.t_enter) >= NB_BOOT_MS)
        {
            nb_begin();
            NB_LOG("[NB] 模块稳定 500ms，开始 AT 握手\r\n");
        }
        break;

    case NB_ST_RUN:
        nb_run();
        break;

    case NB_ST_READY:
        /* 靠 URC 推动：下行在 dispatch，断链在 +QMTSTAT */
        break;

    case NB_ST_ERROR:
        if (nb_elapsed(s_nb.t_enter) >= NB_RECONNECT_MS)
        {
            nb_begin();
            NB_LOG("[NB] 重连：重新握手\r\n");
        }
        break;

    default:
        nb_enter(NB_ST_IDLE);
        break;
    }
}

/* ================== 对外接口 ================== */
void Nb_Init(void)
{
    memset(&s_nb, 0, sizeof(s_nb));
    s_nb.st = NB_ST_IDLE;
    s_nb.step = NB_STEP_ATE0;
    s_nb.pub = NB_PUB_IDLE;
    s_nb.csq = -1;
    snprintf(s_nb.ip, sizeof(s_nb.ip), "0.0.0.0");
    snprintf(s_nb.info, sizeof(s_nb.info), "BC260Y 未握手");
    s_nb.t_enter = Board_Millis();
    s_nb.t_step = s_nb.t_enter;
    s_nb.t_poll = s_nb.t_enter;
    s_nb.t_pub = s_nb.t_enter;

    /* 上电前留在缓冲里的旧字节（模块乱码 / 上次调试残留）全丢掉 */
    Uart_FlushRx(NB_UART_CH);
    NB_LOG("[NB] BC260Y 初始化：UART4(PC10/PC11) 115200，%s:%s\r\n",
           NB_MQTT_HOST, NB_MQTT_PORT);
}

void Nb_Task(void)
{
    nb_pump_rx();      /* 1) 收字节、拆行、认 URC */
    nb_pub_service();  /* 2) 推发布队列（把 payload 分片排进发送缓冲）*/
    nb_tx_service();   /* 3) 发送缓冲每轮最多吐 16 字节 */
    nb_task_state();   /* 4) 推进一格状态机 */
}

bool Nb_Ready(void)
{
    return (s_nb.st == NB_ST_READY);
}

static const char *const s_step_str[] =
{
    "ate0",   /* NB_STEP_ATE0   */
    "at",     /* NB_STEP_AT     */
    "cgmr",   /* NB_STEP_CGMR   */
    "cpin",   /* NB_STEP_CPIN   */
    "csq",    /* NB_STEP_CSQ    */
    "cereg",  /* NB_STEP_CEREG  */
    "cgatt",  /* NB_STEP_CGATT  */
    "icsgp",  /* NB_STEP_QICSGP */
    "qiact",  /* NB_STEP_QIACT  */
    "ip",     /* NB_STEP_CGPADDR*/
    "mtopen", /* NB_STEP_MTOPEN */
    "mtconn", /* NB_STEP_MTCONN */
    "mtsub"   /* NB_STEP_MTSUB  */
};

const char *Nb_StateStr(void)
{
    switch (s_nb.st)
    {
    case NB_ST_IDLE:
        return "idle";

    case NB_ST_RUN:
    {
        uint32_t idx = (uint32_t)s_nb.step;

        if (idx < (sizeof(s_step_str) / sizeof(s_step_str[0])))
        {
            return s_step_str[idx];
        }
        return "run";
    }

    case NB_ST_READY:
        return "ready";

    case NB_ST_ERROR:
        return "err";

    default:
        return "?";
    }
}

bool Nb_Send(const uint8_t *buf, uint16_t len)
{
    if ((buf == NULL) || (len == 0U))
    {
        return false;
    }
    if (s_nb.st != NB_ST_READY)
    {
        return false; /* 未就绪：调用方下一轮再试，不算失败 */
    }
    if (!nb_len_ok(len))
    {
        s_nb.pub_err++;
        NB_LOG("[NB] 上行长度非法（%u，上限 %u）\r\n",
               (unsigned)len, (unsigned)NB_FRAME_MAX);
        return false;
    }
    if (s_nb.q_cnt >= (uint8_t)NB_PUB_DEPTH)
    {
        return false; /* 队列满 */
    }
    memcpy(s_nb.q[s_nb.q_tail], buf, len);
    s_nb.q_len[s_nb.q_tail] = len;
    s_nb.q_tail = (uint8_t)((s_nb.q_tail + 1U) % NB_PUB_DEPTH);
    s_nb.q_cnt++;
    return true;
}

void Nb_SetRxHandler(void (*cb)(const uint8_t *data, uint16_t len))
{
    s_nb.cb = cb;
}

const char *Nb_Info(void)
{
    return s_nb.info;
}

int Nb_Publish(const char *json)
{
    uint16_t len;

    if (json == NULL)
    {
        return 0;
    }
    len = (uint16_t)strlen(json);
    return Nb_Send((const uint8_t *)json, len) ? 1 : 0;
}

const char *Nb_IpAddr(void)
{
    return s_nb.ip;
}

int Nb_SignalCsq(void)
{
    return s_nb.csq;
}

/* 驱动表项：RadioLink 按这个启停 */
const rl_driver_t RlDrv_Nb =
{
    "nb",
    Nb_Init,
    Nb_Task,
    Nb_Ready,
    Nb_StateStr,
    Nb_Send,
    Nb_Info
};

/* ================== 自检：纯逻辑，不碰串口 ================== */
/**
  * 函    数：AT 组包文本自检
  * 返 回 值：0 通过；非 0 失败
  */
static int nb_test_build(void)
{
    char cmd[NB_CMD_MAX];
    char expect[32];
    uint16_t n;

    /* --- QICSGP：APN 必须插进去 --- */
    memset(cmd, 0, sizeof(cmd));
    n = nb_build_icsgp(cmd, (uint16_t)sizeof(cmd));
    if ((n == 0U) || !NB_PREFIX_IS(cmd, "AT+QICSGP=1,1,\""))
    {
        return 1;
    }
    if (strstr(cmd, NB_APN) == NULL)
    {
        return 1;
    }
    if ((cmd[n - 2U] != '\r') || (cmd[n - 1U] != '\n'))
    {
        return 1;
    }

    /* --- QMTOPEN：host 带引号、端口不带引号 --- */
    memset(cmd, 0, sizeof(cmd));
    n = nb_build_open(cmd, (uint16_t)sizeof(cmd));
    if ((n == 0U) || !NB_PREFIX_IS(cmd, "AT+QMTOPEN=0,\""))
    {
        return 1;
    }
    if ((strstr(cmd, NB_MQTT_HOST) == NULL) || (strstr(cmd, NB_MQTT_PORT) == NULL))
    {
        return 1;
    }
    /* 端口不能带引号：主题引号之后直接是「,<port>\r\n」 */
    snprintf(expect, sizeof(expect), "\",%s\r\n", NB_MQTT_PORT);
    if (strstr(cmd, expect) == NULL)
    {
        return 1;
    }

    /* --- QMTCONN：clientid / user / pass 三元组 --- */
    memset(cmd, 0, sizeof(cmd));
    n = nb_build_conn(cmd, (uint16_t)sizeof(cmd));
    if ((n == 0U) || !NB_PREFIX_IS(cmd, "AT+QMTCONN=0,\""))
    {
        return 1;
    }
    if ((strstr(cmd, NB_MQTT_CLIENT_ID) == NULL) ||
        (strstr(cmd, NB_MQTT_USER) == NULL) ||
        (strstr(cmd, NB_MQTT_PASS) == NULL))
    {
        return 1;
    }

    /* --- QMTSUB：主题 + QoS 1 --- */
    memset(cmd, 0, sizeof(cmd));
    n = nb_build_sub(cmd, (uint16_t)sizeof(cmd));
    if ((n == 0U) || !NB_PREFIX_IS(cmd, "AT+QMTSUB=0,1,\""))
    {
        return 1;
    }
    if ((strstr(cmd, NB_MQTT_SUB_TOPIC) == NULL) || (strstr(cmd, "\",1\r\n") == NULL))
    {
        return 1;
    }

    /* --- QMTPUB：第一步只带主题，不许用 QMTPUBEX --- */
    memset(cmd, 0, sizeof(cmd));
    n = nb_build_pub(cmd, (uint16_t)sizeof(cmd));
    if ((n == 0U) || !NB_PREFIX_IS(cmd, "AT+QMTPUB=0,0,0,0,\""))
    {
        return 1;
    }
    if (strstr(cmd, NB_MQTT_PUB_TOPIC) == NULL)
    {
        return 1;
    }
    if (strstr(cmd, "QMTPUBEX") != NULL)
    {
        return 1;
    }
    return 0;
}

/**
  * 函    数：URC / 应答解析自检
  * 返 回 值：0 通过；非 0 失败
  */
static int nb_test_urc(void)
{
    char line[NB_CMD_MAX];
    char out[NB_RX_MAX];
    int v[6];
    int n;
    int stat = 0;
    int rssi = 0;

    /* --- 带主题的下行：转义引号要还原 --- */
    snprintf(line, sizeof(line),
             "+QMTRECV: 0,7,\"%s\",22,\"{\\\"com0\\\":\\\"1\\\"}\"", NB_MQTT_SUB_TOPIC);
    memset(out, 0, sizeof(out));
    n = nb_parse_qmtrecv(line, out, (uint16_t)sizeof(out));
    if ((n <= 0) || (strcmp(out, "{\"com0\":\"1\"}") != 0))
    {
        return 2;
    }

    /* --- 不带主题的下行（固件变体）：唯一引号段就是 payload --- */
    memset(out, 0, sizeof(out));
    n = nb_parse_qmtrecv("+QMTRECV: 0,7,\"{\\\"led\\\":\\\"1\\\"}\"", out, (uint16_t)sizeof(out));
    if ((n <= 0) || (strcmp(out, "{\"led\":\"1\"}") != 0))
    {
        return 2;
    }

    /* --- 不是 +QMTRECV 的行必须拒绝 --- */
    if (nb_parse_qmtrecv("+QMTOPEN: 0,0", out, (uint16_t)sizeof(out)) >= 0)
    {
        return 2;
    }

    /* --- QMTOPEN / QMTCONN / QMTSUB / QMTPUB 的字段口径 --- */
    n = nb_parse_int_list(" 0,0", v, 2);
    if ((n != 2) || (v[0] != 0) || (v[1] != 0))
    {
        return 2;
    }
    n = nb_parse_int_list(" 0,0,0", v, 3);
    if ((n != 3) || (v[1] != 0) || (v[2] != 0))
    {
        return 2;
    }
    /* 任务书口径 "+QMTSUB: 0,1,0,1"：结果码在第 3 段 */
    n = nb_parse_int_list(" 0,1,0,1", v, 4);
    if ((n != 4) || (v[2] != 0))
    {
        return 2;
    }
    /* 有的固件只回 3 段 */
    n = nb_parse_int_list(" 0,1,0", v, 4);
    if ((n != 3) || (v[2] != 0))
    {
        return 2;
    }

    /* --- CSQ：18 正常，99 未知 --- */
    if ((nb_parse_csq("+CSQ: 18,99", &rssi) != 0) || (rssi != 18))
    {
        return 2;
    }
    if ((nb_parse_csq("+CSQ: 99,99", &rssi) != 0) || (rssi != -1))
    {
        return 2;
    }
    if (nb_parse_csq("OK", &rssi) >= 0)
    {
        return 2;
    }

    /* --- CEREG：查询 2 段 / URC 1 段 --- */
    if ((nb_parse_cereg("+CEREG: 0,1", &stat) != 0) || (stat != 1))
    {
        return 2;
    }
    if ((nb_parse_cereg("+CEREG: 5", &stat) != 0) || (stat != 5))
    {
        return 2;
    }
    if (nb_parse_cereg("+CGATT: 1", &stat) >= 0)
    {
        return 2;
    }

    /* --- CGPADDR：取引号里的 IP --- */
    memset(out, 0, sizeof(out));
    if ((nb_parse_cgpaddr("+CGPADDR: 1,\"10.1.2.3\"", out, (uint16_t)sizeof(out)) <= 0) ||
        (strcmp(out, "10.1.2.3") != 0))
    {
        return 2;
    }
    return 0;
}

/**
  * 函    数：发布两步的中间态自检
  * 返 回 值：0 通过；非 0 失败
  */
static int nb_test_pub_fsm(void)
{
    if (nb_pub_next(NB_PUB_WAIT_PROMPT, NB_EV_PROMPT) != NB_PUB_SENDING)
    {
        return 3;
    }
    if (nb_pub_next(NB_PUB_WAIT_PROMPT, NB_EV_TIMEOUT) != NB_PUB_IDLE)
    {
        return 3;
    }
    if (nb_pub_next(NB_PUB_WAIT_PROMPT, NB_EV_ACK_OK) != NB_PUB_WAIT_PROMPT)
    {
        return 3;
    }
    if (nb_pub_next(NB_PUB_SENDING, NB_EV_TX_DONE) != NB_PUB_WAIT_RESULT)
    {
        return 3;
    }
    if (nb_pub_next(NB_PUB_WAIT_RESULT, NB_EV_ACK_OK) != NB_PUB_IDLE)
    {
        return 3;
    }
    if (nb_pub_next(NB_PUB_WAIT_RESULT, NB_EV_ACK_ERR) != NB_PUB_IDLE)
    {
        return 3;
    }
    if (nb_pub_next(NB_PUB_WAIT_RESULT, NB_EV_TIMEOUT) != NB_PUB_IDLE)
    {
        return 3;
    }
    if (nb_pub_next(NB_PUB_WAIT_RESULT, NB_EV_PROMPT) != NB_PUB_WAIT_RESULT)
    {
        return 3;
    }
    /* 结束符分支必须自洽：模式 0 要 1 字节，模式 1 不要 */
    if ((nb_end_len() != 1U) && (nb_end_len() != 0U))
    {
        return 3;
    }
    return 0;
}

/**
  * 函    数：JSON 组包自检
  * 返 回 值：0 通过；非 0 失败
  */
static int nb_test_json(void)
{
    char buf[96];
    uint16_t n;

    memset(buf, 0, sizeof(buf));
    n = nb_build_json(buf, (uint16_t)sizeof(buf), 18, "10.1.2.3");
    if ((n == 0U) || (strcmp(buf, "{\"csq\":18,\"ip\":\"10.1.2.3\"}") != 0))
    {
        return 4;
    }
    if (n != (uint16_t)strlen(buf))
    {
        return 4;
    }

    /* 信号未知时用 -1，不能出现浮点 */
    memset(buf, 0, sizeof(buf));
    n = nb_build_json(buf, (uint16_t)sizeof(buf), -1, "");
    if ((n == 0U) || (strcmp(buf, "{\"csq\":-1,\"ip\":\"\"}") != 0))
    {
        return 4;
    }

    /* 放不下必须返回 0，不能截断后当成功 */
    if (nb_build_json(buf, 8U, 18, "10.1.2.3") != 0U)
    {
        return 4;
    }
    return 0;
}

/**
  * 函    数：长度上限自检
  * 返 回 值：0 通过；非 0 失败
  */
static int nb_test_limits(void)
{
    char tiny[1];
    uint16_t i;
    uint16_t len;
    char out[NB_RX_MAX];
    const char *pre = "+QMTRECV: 0,1,\"t\",300,\"";
    int r;

    /* 上行：1..512 收，0 与 513 拒 */
    if (!nb_len_ok(1U) || !nb_len_ok((uint16_t)NB_FRAME_MAX))
    {
        return 5;
    }
    if (nb_len_ok(0U) || nb_len_ok((uint16_t)(NB_FRAME_MAX + 1U)))
    {
        return 5;
    }

    /* 组包缓冲给 1 字节必须失败（不能写出界）*/
    if (nb_build_pub(tiny, (uint16_t)sizeof(tiny)) != 0U)
    {
        return 5;
    }
    if (nb_build_conn(tiny, (uint16_t)sizeof(tiny)) != 0U)
    {
        return 5;
    }

    /* 下行 payload 超过 NB_RX_MAX-1 必须解析失败，不能截断后当成功 */
    len = (uint16_t)strlen(pre);
    memcpy(s_self_line, pre, (size_t)len);
    for (i = 0U; i < 300U; i++)
    {
        s_self_line[len + i] = 'a';
    }
    s_self_line[len + 300U] = '"';
    s_self_line[len + 301U] = '\0';
    r = nb_parse_qmtrecv(s_self_line, out, (uint16_t)sizeof(out));
    if (r >= 0)
    {
        return 5;
    }
    return 0;
}

int Nb_SelfTest(void)
{
    int rc;

    rc = nb_test_build();
    if (rc != 0)
    {
        return rc;
    }
    rc = nb_test_urc();
    if (rc != 0)
    {
        return rc;
    }
    rc = nb_test_pub_fsm();
    if (rc != 0)
    {
        return rc;
    }
    rc = nb_test_json();
    if (rc != 0)
    {
        return rc;
    }
    return nb_test_limits();
}
