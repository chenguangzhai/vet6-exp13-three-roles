/**
  * 4G 层后端之一：EC600M（移远）+ QMT 系列 AT —— 官方实验 13 网关协议
  *
  * ================== 这个文件为什么存在 ==================
  *   cell.c 只管「上层统一接口 + 后端分发」，AT 细节全关在这里。
  *   官方参考：STM32 实验例程 13 网关 HARDWARE/EC600M/EC600M.c
  *   但官方是「发一条 → delay_ms(100) → strstr 找 OK → 找不到 while 重试 50 次」的
  *   阻塞写法，主循环会被拖到几十秒。这里按方案文档 §9 改成非阻塞状态机：
  *   串口字节先进环形缓冲，Task 里拆行、按状态认 URC，等待全部由 Board_Millis() 超时判。
  *
  * ================== 状态流（每一步都有超时，失败统一进 ERROR）==================
  *   IDLE   上电等 500ms（裸模块，不控 PWRKEY/RESET）           --500ms--> AT
  *   AT     每 500ms 发 "AT"，要 OK                             --12s超时--> ERROR
  *   NET    先 AT+CGATT=1，再每 1s 轮询 AT+CGATT? / 每 4s AT+QNWINFO  --30s超时--> ERROR
  *          看到 "+CGATT: 1" 说明 GPRS 已附着
  *   OPEN   AT+QMTCFG="recv/mode" / "keepalive"（照抄官方），
  *          再 AT+QMTOPEN=0,"host",1883，等 "+QMTOPEN: 0,0"    --15s超时--> ERROR
  *   CONN   AT+QMTCONN=0,"clientid","user","pass"，等 "+QMTCONN: 0,0,0"
  *                                                              --15s超时--> ERROR
  *   SUB    AT+QMTSUB=0,1,"<sub_topic>",1，等 "+QMTSUB: 0,<id>,0"
  *                                                              --10s超时--> ERROR
  *   READY  可以发布；收 +QMTRECV 交回调；收 +QMTSTAT 非 0 说明被服务器踢 → ERROR
  *   ERROR  尽力 AT+QMTCLOSE=0，清发布队列，等 CELL_RECONNECT_MS(5s) 回 AT
  *
  * ================== 发布为什么是两步 ==================
  *   官方（也是 Quectel 手册）的口径：
  *     1) 发 AT+QMTPUB=0,0,0,0,"<pub_topic>"，模块回一个孤立的 '>'（后面没有换行）；
  *     2) 发 JSON 原始字节 + 0x1A，模块回 "+QMTPUB: 0,0,0"（第 3 个字段 0 = 成功）。
  *   AT+QMTPUBEX 是「一条命令带 payload」的长参数形式，模块/固件版本兼容性差，
  *   比赛现场不要用。这里严格按两步做，等 '>' 的上限 1s。
  *
  * ================== 非阻塞与耗时 ==================
  *   BSP 的 Uart_Write 是阻塞式 HAL_UART_Transmit（无发送环形队列），
  *   所以把最长的 JSON payload 按 16 字节一片分发（16B@115200 ≈ 1.4ms），
  *   单次 Task 不会因为一包 256B 上行卡 20 多毫秒。
  *   一条 AT 指令（≤60B）仍是整条发，约 5ms，属「极少数」开销。
  */
#include "ec600m.h"
#include "board_module.h"   /* Board_ModuleReset：PE11 硬复位 4G 模组 */

#include <stdio.h>
#include <stdlib.h>
#include <string.h>

/* ================== 内部参数 ================== */
/* +QMTRECV 整行上限：256B payload 最坏情况全被转义成 2 倍，再留前缀余量 */
#define EC600M_LINE_MAX           576U
#define EC600M_CMD_MAX            192U  /* 单条 AT 指令缓冲 */
#define EC600M_PUB_DEPTH          3U    /* 发布队列深度（契约要求 2~3） */
#define EC600M_TX_CHUNK           16U   /* payload 分片字节数（≈1.4ms/片） */
#define EC600M_PUB_END            0x1AU /* MQTT 发布结束符 Ctrl-Z */

/* 各步超时 / 轮询间隔（毫秒） */
#define EC600M_BOOT_MS            5000U  /* 官方 PE11 复位后等 5s 冷启动（不是 500ms） */
#define EC600M_AT_RETRY_MS        500U
#define EC600M_AT_TIMEOUT_MS      12000U
#define EC600M_NET_POLL_MS        1000U
#define EC600M_NET_QNWINFO_MS     4000U
#define EC600M_NET_TIMEOUT_MS     30000U
#define EC600M_OPEN_TIMEOUT_MS    15000U
#define EC600M_CONN_TIMEOUT_MS    15000U
#define EC600M_SUB_TIMEOUT_MS     10000U
#define EC600M_PUB_PROMPT_MS      1000U /* 等 '>' 的上限（契约建议 1s） */
#define EC600M_PUB_RESULT_MS      5000U /* 等 +QMTPUB 结果的上限 */
#define EC600M_PUB_FAIL_MAX       3U    /* 连续失败几次就判定链路坏了去重连 */
#define EC600M_OPEN_RETRY_MAX     2U    /* QMTOPEN 错误码重试次数 */

/* 日志统一出口：只走调试串口，不用 printf（避免和 Keil 半主机/重定向纠缠） */
#define EC_LOG(...)               Uart_Printf(UART_Debug, __VA_ARGS__)

/* 前缀断言：只对字面量用（sizeof 才能拿到长度），省得手数 "AT+..." 有多少字节 */
#define EC_PREFIX_IS(buf, lit)    (strncmp((buf), (lit), sizeof(lit) - 1U) == 0)

/* 发布子状态：IDLE → 等 '>' → 分片发字节 → 等 +QMTPUB: 0,0,0 */
typedef enum
{
    EC600M_PUB_IDLE = 0,
    EC600M_PUB_WAIT_PROMPT,
    EC600M_PUB_SENDING,
    EC600M_PUB_WAIT_RESULT
} ec600m_pub_state_t;

/* 发布子状态的事件（纯逻辑，自检直接喂事件验证迁移，不需要真实模块） */
typedef enum
{
    EC600M_EV_NONE = 0,
    EC600M_EV_PROMPT,   /* 收到 '>' */
    EC600M_EV_TX_DONE,  /* JSON + 0x1A 发完 */
    EC600M_EV_ACK_OK,   /* +QMTPUB: 0,0,0 或 OK */
    EC600M_EV_ACK_ERR,  /* +QMTPUB: 0,0,<非0> 或 ERROR */
    EC600M_EV_TIMEOUT   /* 该步超时 */
} ec600m_pub_ev_t;

/* ================== 模块内状态 ================== */
static struct
{
    cell_state_t st;            /* 主状态机当前状态 */
    uint32_t t_enter;           /* 进入当前状态的时刻 */
    uint32_t t_tx;              /* 最近一次发 AT 指令的时刻 */
    uint32_t t_net_poll;        /* 最近一次 CGATT 轮询时刻 */
    uint32_t t_qninfo;          /* 最近一次 QNWINFO 轮询时刻 */
    uint32_t t_pub;             /* 最近一次发布子状态切换时刻 */

    bool got_ok;                /* 当前状态下收到 "OK" */
    bool got_err;               /* 当前状态下收到 "ERROR"/"+CME ERROR" */
    bool prompt_seen;           /* 当前发布收到 '>' */
    bool pub_ack_seen;          /* 当前发布收到 +QMTPUB 结果 */
    bool pub_ack_ok;            /* 上述结果是否成功 */

    uint8_t open_retry;         /* QMTOPEN 错误码已重试次数 */
    uint8_t pub_fail_streak;    /* 发布连续失败次数 */

    ec600m_pub_state_t pub;     /* 发布子状态 */
    uint16_t pub_off;           /* SENDING 已排入发送缓冲的字节偏移 */
    bool pub_staged;            /* 最后一片 + 0x1A 是否已全部排入发送缓冲 */

    /* 发送缓冲：BSP 的 Uart_Write 是阻塞式整包发送，这里统一按 16B 一片
       交给 tx_service 慢慢吐，保证单次 Task 的串口阻塞只有 ~1.4ms */
    char tx[EC600M_CMD_MAX + 8];
    uint16_t tx_len;
    uint16_t tx_off;
    uint8_t open_step;          /* OPEN 段逐条发指令的步进（0 起） */

    char q[EC600M_PUB_DEPTH][CELL_RX_JSON_MAX]; /* 发布队列（保持到发完才出队） */
    uint16_t q_len[EC600M_PUB_DEPTH];
    uint8_t q_head;
    uint8_t q_tail;
    uint8_t q_cnt;

    char line[EC600M_LINE_MAX]; /* 行缓冲：\r\n 断行，超长标记后丢弃 */
    uint16_t line_len;
    bool line_ovf;

    uint32_t at_ok;             /* 收到的 OK 行数（诊断用） */
    uint32_t at_err;            /* 收到的 ERROR 行数（诊断用） */
    uint32_t pub_ok;            /* 发布成功条数 */
    uint32_t pub_err;           /* 发布失败条数 */

    cell_downlink_cb_t cb;      /* 下行回调 */
    char rx_json[CELL_RX_JSON_MAX]; /* 解析出的 payload（静态，回调期间有效） */
} s_ec;

/* 自检用的超长行缓冲（只在 Ec600m_SelfTest 里用，放静态避免吃主栈） */
static char s_self_line[400];

/* 前置声明：pump 拆出行后要分发，dispatch 里又会用到错误入口 */
static void ec600m_dispatch_line(const char *line);
static void ec600m_goto_error(const char *why);
static void ec600m_publish_service(void);

/* ================== 小工具 ================== */
static uint32_t ec600m_elapsed(uint32_t since)
{
    return (uint32_t)(Board_Millis() - since);
}

/* 发送缓冲是否已吐空 */
static bool ec600m_tx_idle(void)
{
    return (s_ec.tx_off >= s_ec.tx_len);
}

/**
  * 函    数：把一条 AT 指令排进发送缓冲（不直接写串口）
  * 返 回 值：true = 已排入；false = 缓冲里还有没吐完的字节，调用方下次再排
  * 说    明：单条指令最长 EC600M_CMD_MAX，缓冲开 192+8 够放。
  */
static bool ec600m_send(const char *text)
{
    size_t len;

    if ((text == NULL) || (text[0] == '\0') || !ec600m_tx_idle())
    {
        return false;
    }
    len = strlen(text);
    if (len > sizeof(s_ec.tx))
    {
        return false;
    }
    memcpy(s_ec.tx, text, len);
    s_ec.tx_len = (uint16_t)len;
    s_ec.tx_off = 0U;
    return true;
}

/**
  * 函    数：发送缓冲泵：每轮最多吐 EC600M_TX_CHUNK(16) 字节
  * 注    意：16B@115200 ≈ 1.4ms，是单次 Task 里唯一可能阻塞的地方；
  *           吐空时才更新 t_tx，状态机用 t_tx 判「这条指令是否已发完」。
  */
static void ec600m_tx_service(void)
{
    uint16_t remain;
    uint16_t chunk;

    if (ec600m_tx_idle())
    {
        return;
    }
    remain = (uint16_t)(s_ec.tx_len - s_ec.tx_off);
    chunk = (remain > EC600M_TX_CHUNK) ? EC600M_TX_CHUNK : remain;
    Uart_Write(CELL_UART_CH, (const uint8_t *)&s_ec.tx[s_ec.tx_off], chunk);
    s_ec.tx_off = (uint16_t)(s_ec.tx_off + chunk);
    if (s_ec.tx_off >= s_ec.tx_len)
    {
        s_ec.tx_len = 0U;
        s_ec.tx_off = 0U;
        s_ec.t_tx = Board_Millis();
    }
}

/* 进入某状态：统一清「本步响应」标志，避免上一步的 OK/ERROR 串到下一步 */
static void ec600m_enter(cell_state_t st)
{
    s_ec.st = st;
    s_ec.t_enter = Board_Millis();
    s_ec.got_ok = false;
    s_ec.got_err = false;
    s_ec.prompt_seen = false;
    s_ec.pub_ack_seen = false;
    if (st == CELL_ST_OPEN)
    {
        s_ec.open_step = 0U; /* 每次进 OPEN 都从「发 recv/mode」开始 */
    }
    if ((st == CELL_ST_AT) || (st == CELL_ST_ERROR))
    {
        /* 重新握手 / 判死时把残留字节清干净：上一个会话尾巴上的 OK、ERROR、
           +QMTSTAT 之类如果留在缓冲里，会被这次握手当成应答，白白推进状态 */
        Uart_FlushRx(CELL_UART_CH);
        s_ec.line_len = 0U;
    }
}

static void ec600m_reset_pub(void)
{
    s_ec.pub = EC600M_PUB_IDLE;
    s_ec.pub_off = 0U;
    s_ec.pub_staged = false;
    s_ec.prompt_seen = false;
    s_ec.pub_ack_seen = false;
    s_ec.pub_ack_ok = false;
    s_ec.q_head = 0U;
    s_ec.q_tail = 0U;
    s_ec.q_cnt = 0U;
}

static void ec600m_q_pop(void)
{
    if (s_ec.q_cnt == 0U)
    {
        return;
    }
    s_ec.q_head = (uint8_t)((s_ec.q_head + 1U) % EC600M_PUB_DEPTH);
    s_ec.q_cnt--;
}

/**
  * 函    数：失败统一入口：尽力关会话、清队列、等 5s 从 AT 重来
  * 注    意：已在 ERROR 时直接返回，避免 URC 连发把重连计时不断往后推。
  */
static void ec600m_goto_error(const char *why)
{
    static const char close_cmd[] = "AT+QMTCLOSE=0\r\n";
    uint16_t i;
    uint16_t off = 0U;
    bool end_sent = false;
    bool need_end;

    if (s_ec.st == CELL_ST_ERROR)
    {
        return;
    }
    EC_LOG("[CELL] 进入 ERROR（%s），%u ms 后重连\r\n",
           (why != NULL) ? why : "?", (unsigned)CELL_RECONNECT_MS);

    /* 发送缓冲里可能还压着半包 payload：直接丢掉会让模块永远停在「等数据」状态，
       后面所有 AT 都被当成 payload。所以先看 0x1A 到底发出去没有，
       没发就补一个结束符，再把 QMTCLOSE 接在后面一起排队。 */
    for (i = 0U; i < s_ec.tx_off; i++)
    {
        if (s_ec.tx[i] == (char)EC600M_PUB_END)
        {
            end_sent = true;
        }
    }
    /* 只要发布流程已经起步，就无法确定模块此刻是否在「等数据」模式：
       QMTPUB 行可能已经进模块、而 '>' 还躺在接收缓冲里没被 pump 到。
       此时必须补 0x1A 把它拽出数据模式，否则后面的 AT+QMTCLOSE 会被当 payload 吃掉。 */
    need_end = ((s_ec.pub == EC600M_PUB_SENDING) ||
                (s_ec.pub == EC600M_PUB_WAIT_PROMPT)) &&
               !end_sent;

    s_ec.tx_len = 0U;
    s_ec.tx_off = 0U;
    if (need_end)
    {
        s_ec.tx[off] = (char)EC600M_PUB_END;
        off++;
        /* 补一个换行：万一 QMTPUB 指令本身被我们拦腰截断，模块手里还有半行命令，
           这个 CRLF 把半行收尾掉，后面的 QMTCLOSE 才能被当成新命令解析 */
        s_ec.tx[off] = '\r';
        off++;
        s_ec.tx[off] = '\n';
        off++;
    }
    for (i = 0U; i < (uint16_t)(sizeof(close_cmd) - 1U); i++)
    {
        s_ec.tx[off] = close_cmd[i];
        off++;
    }
    s_ec.tx_len = off;

    /* 正在发的那一条随会话一起废掉，计入失败，避免统计漏账
       （已在 IDLE 时说明队列里只是排队的，没真正发出，不算失败） */
    if (s_ec.pub != EC600M_PUB_IDLE)
    {
        s_ec.pub_err++;
        EC_LOG("[CELL] 在飞发布被丢弃，计入失败\r\n");
    }
    ec600m_reset_pub();
    s_ec.open_retry = 0U;
    s_ec.pub_fail_streak = 0U;
    ec600m_enter(CELL_ST_ERROR);
}

/* ================== 纯逻辑：组包（不碰串口，便于自检）================== */
static uint16_t ec600m_build_open(char *out, uint16_t cap)
{
    int n;

    if ((out == NULL) || (cap == 0U))
    {
        return 0U;
    }
    /* 官方：AT+QMTOPEN=0,"113.249.110.7",1883  —— 端口不带引号 */
    n = snprintf(out, (size_t)cap, "AT+QMTOPEN=0,\"%s\",%s\r\n",
                 CELL_MQTT_HOST, CELL_MQTT_PORT);
    if ((n <= 0) || ((uint16_t)n >= cap))
    {
        return 0U;
    }
    return (uint16_t)n;
}

static uint16_t ec600m_build_conn(char *out, uint16_t cap)
{
    int n;

    if ((out == NULL) || (cap == 0U))
    {
        return 0U;
    }
    /* 官方：AT+QMTCONN=0,"S&ZNWLSXYJPT01&152&12","admin","admin123" */
    n = snprintf(out, (size_t)cap, "AT+QMTCONN=0,\"%s\",\"%s\",\"%s\"\r\n",
                 CELL_MQTT_CLIENT_ID, CELL_MQTT_USER, CELL_MQTT_PASS);
    if ((n <= 0) || ((uint16_t)n >= cap))
    {
        return 0U;
    }
    return (uint16_t)n;
}

static uint16_t ec600m_build_sub(char *out, uint16_t cap)
{
    int n;

    if ((out == NULL) || (cap == 0U))
    {
        return 0U;
    }
    /* 与官方逐字一致：QoS = 0（最后一位）。用 QoS1 会让部分平台的
       +QMTSUB 回执与下行投递行为不同，官方例程的取值才是能互通的那个。 */
    n = snprintf(out, (size_t)cap, "AT+QMTSUB=0,1,\"%s\",0\r\n", CELL_MQTT_SUB_TOPIC);
    if ((n <= 0) || ((uint16_t)n >= cap))
    {
        return 0U;
    }
    return (uint16_t)n;
}

static uint16_t ec600m_build_pub(char *out, uint16_t cap)
{
    int n;

    if ((out == NULL) || (cap == 0U))
    {
        return 0U;
    }
    /* 两步发布的第一步：只发主题，payload 等 '>' 之后单独发 */
    n = snprintf(out, (size_t)cap, "AT+QMTPUB=0,0,0,0,\"%s\"\r\n", CELL_MQTT_PUB_TOPIC);
    if ((n <= 0) || ((uint16_t)n >= cap))
    {
        return 0U;
    }
    return (uint16_t)n;
}

/**
  * 函    数：发布子状态迁移（纯函数：真实状态机与自检共用同一张迁移表）
  */
static ec600m_pub_state_t ec600m_pub_next(ec600m_pub_state_t cur, ec600m_pub_ev_t ev)
{
    switch (cur)
    {
    case EC600M_PUB_WAIT_PROMPT:
        if (ev == EC600M_EV_PROMPT)
        {
            return EC600M_PUB_SENDING;
        }
        if (ev == EC600M_EV_TIMEOUT)
        {
            return EC600M_PUB_IDLE;
        }
        return cur; /* 其它事件（乱序/无关 URC）不许推动状态 */

    case EC600M_PUB_SENDING:
        if (ev == EC600M_EV_TX_DONE)
        {
            return EC600M_PUB_WAIT_RESULT;
        }
        if (ev == EC600M_EV_TIMEOUT)
        {
            return EC600M_PUB_IDLE;
        }
        return cur;

    case EC600M_PUB_WAIT_RESULT:
        if ((ev == EC600M_EV_ACK_OK) || (ev == EC600M_EV_ACK_ERR) ||
            (ev == EC600M_EV_TIMEOUT))
        {
            return EC600M_PUB_IDLE;
        }
        return cur;

    case EC600M_PUB_IDLE:
    default:
        return EC600M_PUB_IDLE;
    }
}

/**
  * 函    数：上行 JSON 长度是否合法（0 或 ≥ 上限都拒，上限含结尾 NUL）
  */
static bool ec600m_json_len_ok(uint16_t len)
{
    return (len > 0U) && (len < (uint16_t)CELL_RX_JSON_MAX);
}

/**
  * 函    数：payload 转义还原
  * 参    数：src/src_len 模块给的原始片段；out/cap 输出缓冲
  * 返 回 值：输出字节数（不含 NUL）；<0 = 参数错或输出放不下
  * 说    明：官方 EC600M.c 只做 strncpy 不做还原，平台下发带 \" 的 JSON
  *           会被 cJSON 解析失败，所以这里补上还原（\" \\ \/ \n \r \t）。
  */
static int ec600m_unescape(const char *src, uint16_t src_len, char *out, uint16_t cap)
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
            default:   c = e;    break; /* 未知转义：原样保留后一个字符 */
            }
        }
        if ((uint16_t)(o + 1U) >= cap)
        {
            return -2; /* 放不下（含结尾 NUL 的余量） */
        }
        out[o] = c;
        o++;
    }
    out[o] = '\0';
    return (int)o;
}

/**
  * 函    数：解析一行 +QMTRECV，取出并还原 payload
  * 格    式：+QMTRECV: <client_idx>,<msg_id>,"<topic>",<len>,"<payload>"
  * 返 回 值：payload 字节数（≥0）；<0 = 不是这行/解析失败/放不下
  * 说    明：payload 允许不带引号（个别固件直接输出裸 JSON），也允许
  *           尾部再跟内容；取「最后一个引号」是照官方 extract_json_payload 的口径。
  */
static int ec600m_parse_recv(const char *line, char *out, uint16_t cap)
{
    const char *p;
    const char *q;
    const char *end;
    const char *close;
    char *endp = NULL;
    unsigned long declared;

    if ((line == NULL) || (out == NULL) || (cap == 0U))
    {
        return -1;
    }
    if (strncmp(line, "+QMTRECV:", 9U) != 0)
    {
        return -2;
    }

    /* 1) 第一个引号是主题起点，配对的引号是主题终点 */
    p = strchr(line + 9, '"');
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
    p = q + 1;

    /* 2) 长度字段 */
    while ((*p == ',') || (*p == ' '))
    {
        p++;
    }
    declared = strtoul(p, &endp, 10);
    if (endp == p)
    {
        return -5;
    }
    p = endp;
    while ((*p == ',') || (*p == ' '))
    {
        p++;
    }

    /* 3) payload：带引号就取到最后一个引号，不带就取到行尾 */
    if (*p == '"')
    {
        p++;
        close = strrchr(p, '"');
        end = ((close != NULL) && (close > p)) ? close : (p + strlen(p));
    }
    else
    {
        end = p + strlen(p);
    }
    if (end < p)
    {
        return -6;
    }

    (void)declared; /* 声明长度与实际片段不一致（转义口径）不判死，只按实际解 */
    return ec600m_unescape(p, (uint16_t)(end - p), out, cap);
}

/* ================== 串口取字节 / 拆行 ================== */
/**
  * 函    数：把 UART4 里的字节搬进行缓冲，遇到 \n 就交出去
  * 注    意：'>' 是发布提示符，单独出现且不带换行，所以字节级先截住，
  *           不参与拆行（JSON 正文里不会出现 '>'）。
  */
static void ec600m_pump_rx(void)
{
    uint8_t buf[64];
    uint16_t n;
    uint16_t i;
    uint8_t rounds = 0U;
    char c;

    /* 每次 Task 最多读 4×64 = 256 字节：够一整条 URC，又不把主循环拖长 */
    while (rounds < 4U)
    {
        n = Uart_Read(CELL_UART_CH, buf, (uint16_t)sizeof(buf));
        if (n == 0U)
        {
            break;
        }
        for (i = 0U; i < n; i++)
        {
            c = (char)buf[i];
            if (c == '>')
            {
                if (s_ec.pub == EC600M_PUB_WAIT_PROMPT)
                {
                    s_ec.prompt_seen = true;
                }
                continue;
            }
            if ((c == '\r') || (c == '\n'))
            {
                if (c == '\n')
                {
                    s_ec.line[s_ec.line_len] = '\0';
                    if (s_ec.line_ovf)
                    {
                        EC_LOG("[CELL] 收到超长行（>%u 字节），已丢弃\r\n",
                               (unsigned)(EC600M_LINE_MAX - 1U));
                        s_ec.line_ovf = false;
                    }
                    else
                    {
                        ec600m_dispatch_line(s_ec.line);
                    }
                    s_ec.line_len = 0U;
                }
                continue;
            }
            if (s_ec.line_len < (uint16_t)(EC600M_LINE_MAX - 1U))
            {
                s_ec.line[s_ec.line_len] = c;
                s_ec.line_len++;
            }
            else
            {
                s_ec.line_ovf = true;
            }
        }
        rounds++;
    }
}

/* ================== 行分发：认 QMT 应答 / URC ================== */
/**
  * 函    数：处理一行 AT 响应或 URC
  * 说    明：只按「当前状态」认对应应答，跨状态的应答一律不推动状态机，
  *           这样 URC 与命令回混在一起也不会误判。
  */
static void ec600m_dispatch_line(const char *line)
{
    int a = 0;
    int b = 0;
    int c = 0;
    int cnt = 0;

    if (line[0] == '\0')
    {
        return;
    }

    /* ---------- 下行数据 URC ---------- */
    if (strncmp(line, "+QMTRECV:", 9U) == 0)
    {
        int n = ec600m_parse_recv(line, s_ec.rx_json, (uint16_t)sizeof(s_ec.rx_json));
        if (n < 0)
        {
            EC_LOG("[CELL] 下行解析失败(%d)\r\n", n);
            return;
        }
        /* 日志只截 64 字节：整条 256B payload 打到 115200 要 20 多 ms */
        EC_LOG("[CELL] 下行 %d 字节：%.64s\r\n", n, s_ec.rx_json);
        if (s_ec.cb != NULL)
        {
            s_ec.cb(s_ec.rx_json);
        }
        return;
    }

    /* ---------- 链路被服务器关闭：任何状态下都说明 QMT 会话废了 ---------- */
    if (strncmp(line, "+QMTSTAT:", 9U) == 0)
    {
        cnt = sscanf(line + 9, " %d,%d", &a, &b);
        if ((cnt >= 2) && (b != 0))
        {
            EC_LOG("[CELL] 链路被关闭（+QMTSTAT %d,%d）\r\n", a, b);
            ec600m_goto_error("QMTSTAT");
        }
        return;
    }

    /* ---------- 网络附着状态（NET 段轮询）---------- */
    if (strncmp(line, "+CGATT:", 7U) == 0)
    {
        if ((s_ec.st == CELL_ST_NET) && (atoi(line + 7) == 1))
        {
            EC_LOG("[CELL] GPRS 已附着，开始 MQTT 握手\r\n");
            /* 三条指令（recv/mode、keepalive、QMTOPEN）交给 OPEN 段逐条发，
               一条发完再发下一条，避免一次 Task 里连写 100+ 字节 */
            ec600m_enter(CELL_ST_OPEN);
        }
        return;
    }

    if (strncmp(line, "+QNWINFO:", 9U) == 0)
    {
        EC_LOG("[CELL] 网络信息：%s\r\n", line);
        return;
    }

    /* ---------- QMTOPEN 结果 ---------- */
    if (strncmp(line, "+QMTOPEN:", 9U) == 0)
    {
        if (s_ec.st != CELL_ST_OPEN)
        {
            return;
        }
        cnt = sscanf(line + 9, " %d,%d", &a, &b);
        if (cnt >= 2)
        {
            if (b == 0)
            {
                char cmd[EC600M_CMD_MAX];
                ec600m_enter(CELL_ST_CONN);
                if (ec600m_build_conn(cmd, (uint16_t)sizeof(cmd)) != 0U)
                {
                    ec600m_send(cmd);
                }
                else
                {
                    ec600m_goto_error("QMTCONN 组包失败");
                }
            }
            else if (s_ec.open_retry < EC600M_OPEN_RETRY_MAX)
            {
                s_ec.open_retry++;
                EC_LOG("[CELL] QMTOPEN 失败（错误码 %d），第 %u 次重试\r\n",
                       b, (unsigned)s_ec.open_retry);
                s_ec.t_enter = Board_Millis(); /* 重试不重置整个 OPEN 超时预算太多 */
                {
                    char cmd[EC600M_CMD_MAX];
                    if (ec600m_build_open(cmd, (uint16_t)sizeof(cmd)) != 0U)
                    {
                        ec600m_send(cmd);
                    }
                }
            }
            else
            {
                ec600m_goto_error("QMTOPEN 错误码");
            }
        }
        return;
    }

    /* ---------- QMTCONN 结果 ---------- */
    if (strncmp(line, "+QMTCONN:", 9U) == 0)
    {
        if (s_ec.st != CELL_ST_CONN)
        {
            return;
        }
        cnt = sscanf(line + 9, " %d,%d,%d", &a, &b, &c);
        if (cnt >= 3)
        {
            if ((b == 0) && (c == 0))
            {
                char cmd[EC600M_CMD_MAX];
                ec600m_enter(CELL_ST_SUB);
                if (ec600m_build_sub(cmd, (uint16_t)sizeof(cmd)) != 0U)
                {
                    ec600m_send(cmd);
                }
                else
                {
                    ec600m_goto_error("QMTSUB 组包失败");
                }
            }
            else
            {
                EC_LOG("[CELL] QMTCONN 失败（%d,%d）\r\n", b, c);
                ec600m_goto_error("QMTCONN 错误码");
            }
        }
        return;
    }

    /* ---------- QMTSUB 结果 ---------- */
    if (strncmp(line, "+QMTSUB:", 8U) == 0)
    {
        if (s_ec.st != CELL_ST_SUB)
        {
            return;
        }
        cnt = sscanf(line + 8, " %d,%d,%d", &a, &b, &c);
        /* 有的固件只回 "+QMTSUB: 0"；字段不足时按成功处理，靠后面的发布验证 */
        if ((cnt >= 3) && (c != 0))
        {
            EC_LOG("[CELL] QMTSUB 失败（结果码 %d）\r\n", c);
            ec600m_goto_error("QMTSUB 错误码");
        }
        else
        {
            ec600m_enter(CELL_ST_READY);
            EC_LOG("[CELL] MQTT 就绪：%s:%s 上行 %s\r\n",
                   CELL_MQTT_HOST, CELL_MQTT_PORT, CELL_MQTT_PUB_TOPIC);
        }
        return;
    }

    /* ---------- QMTPUB 结果（两步发布的第二步应答）---------- */
    if (strncmp(line, "+QMTPUB:", 8U) == 0)
    {
        /* 数据吐空后模块可能立刻回执，而本轮 pump_rx 早于 TX_DONE 检测，
           所以 SENDING 阶段也要收：回执可能比状态迁移先到 */
        if (((s_ec.pub == EC600M_PUB_SENDING) || (s_ec.pub == EC600M_PUB_WAIT_RESULT)) &&
            (sscanf(line + 8, " %d,%d,%d", &a, &b, &c) == 3))
        {
            s_ec.pub_ack_seen = true;
            s_ec.pub_ack_ok = (c == 0);
        }
        return;
    }

    /* ---------- 通用 OK / ERROR ---------- */
    if (strcmp(line, "OK") == 0)
    {
        s_ec.at_ok++;
        s_ec.got_ok = true;
        if (s_ec.pub == EC600M_PUB_WAIT_RESULT)
        {
            /* 契约允许「+QMTPUB: 0,0,0 或 OK」两种成功口径 */
            s_ec.pub_ack_seen = true;
            s_ec.pub_ack_ok = true;
        }
        return;
    }
    if ((strcmp(line, "ERROR") == 0) || (strncmp(line, "+CME ERROR", 10U) == 0))
    {
        s_ec.at_err++;
        s_ec.got_err = true;
        if (s_ec.pub == EC600M_PUB_WAIT_RESULT)
        {
            s_ec.pub_ack_seen = true;
            s_ec.pub_ack_ok = false;
        }
        return;
    }

    /* 其余（RDY / +CPIN / 回显 等）不推动状态机，忽略 */
}

/* ================== 发布服务 ================== */
static void ec600m_pub_start(void)
{
    char cmd[EC600M_CMD_MAX];
    uint16_t n;

    n = ec600m_build_pub(cmd, (uint16_t)sizeof(cmd));
    if (n == 0U)
    {
        s_ec.pub_err++;
        ec600m_q_pop();
        return;
    }
    if (!ec600m_tx_idle() || !ec600m_send(cmd))
    {
        return; /* 发送缓冲还被上一条占着，下一轮再起这一包 */
    }
    s_ec.prompt_seen = false;
    s_ec.pub_ack_seen = false;
    s_ec.pub_ack_ok = false;
    s_ec.pub_off = 0U;
    s_ec.pub_staged = false;
    s_ec.t_pub = Board_Millis();
    s_ec.pub = EC600M_PUB_WAIT_PROMPT;
}

/**
  * 函    数：把下一片 payload 排进发送缓冲（最后一片连带 0x1A 一起排）
  * 返 回 值：true = JSON 与结束符都已排入（注意：≠ 已经发完，等 tx_service 吐空）
  * 前    提：调用前 ec600m_tx_idle() 为真（调用方保证）
  */
static bool ec600m_pub_stage_chunk(void)
{
    const char *p = s_ec.q[s_ec.q_head];
    uint16_t len = s_ec.q_len[s_ec.q_head];
    uint16_t remain;
    uint16_t chunk;

    if (s_ec.pub_off >= len)
    {
        s_ec.tx[0] = (char)EC600M_PUB_END;
        s_ec.tx_len = 1U;
        s_ec.tx_off = 0U;
        return true;
    }
    remain = (uint16_t)(len - s_ec.pub_off);
    chunk = (remain > EC600M_TX_CHUNK) ? EC600M_TX_CHUNK : remain;
    memcpy(s_ec.tx, p + s_ec.pub_off, chunk);
    s_ec.pub_off = (uint16_t)(s_ec.pub_off + chunk);
    if (s_ec.pub_off >= len)
    {
        s_ec.tx[chunk] = (char)EC600M_PUB_END; /* 与最后一片同包排 0x1A */
        s_ec.tx_len = (uint16_t)(chunk + 1U);
        s_ec.tx_off = 0U;
        return true;
    }
    s_ec.tx_len = chunk;
    s_ec.tx_off = 0U;
    return false;
}

/**
  * 函    数：发布队列推动器（只在 READY 下启动；单飞，一包发完才下一包）
  */
static void ec600m_publish_service(void)
{
    uint32_t now = Board_Millis();
    ec600m_pub_ev_t ev = EC600M_EV_NONE;

    if (s_ec.pub == EC600M_PUB_IDLE)
    {
        if ((s_ec.st == CELL_ST_READY) && (s_ec.q_cnt > 0U))
        {
            ec600m_pub_start();
        }
        return;
    }

    if (s_ec.pub == EC600M_PUB_WAIT_PROMPT)
    {
        if (s_ec.prompt_seen)
        {
            ev = EC600M_EV_PROMPT;
        }
        else if (ec600m_elapsed(s_ec.t_pub) >= EC600M_PUB_PROMPT_MS)
        {
            ev = EC600M_EV_TIMEOUT;
        }
    }
    else if (s_ec.pub == EC600M_PUB_SENDING)
    {
        if (s_ec.pub_staged)
        {
            /* 最后一片 + 0x1A 已在缓冲里，等它吐空才算这一包发完 */
            if (ec600m_tx_idle())
            {
                ev = EC600M_EV_TX_DONE;
            }
        }
        else if (ec600m_tx_idle())
        {
            s_ec.pub_staged = ec600m_pub_stage_chunk();
        }
    }
    else /* EC600M_PUB_WAIT_RESULT */
    {
        if (s_ec.pub_ack_seen)
        {
            ev = (s_ec.pub_ack_ok) ? EC600M_EV_ACK_OK : EC600M_EV_ACK_ERR;
        }
        else if (ec600m_elapsed(s_ec.t_pub) >= EC600M_PUB_RESULT_MS)
        {
            ev = EC600M_EV_TIMEOUT;
        }
    }

    if (ev == EC600M_EV_NONE)
    {
        return;
    }

    s_ec.pub = ec600m_pub_next(s_ec.pub, ev);

    switch (ev)
    {
    case EC600M_EV_PROMPT:
        s_ec.pub_off = 0U;
        s_ec.pub_staged = false;
        s_ec.t_pub = now;
        break;

    case EC600M_EV_TX_DONE:
        /* 不清 pub_ack_seen：分片发送时最后一片吐空的那一轮，模块的
           +QMTPUB 回执可能已经先被 pump_rx 收下（此时还在 SENDING），
           清掉就会把这条回执丢掉、白等 5s 超时 */
        s_ec.t_pub = now;
        break;

    case EC600M_EV_ACK_OK:
        s_ec.pub_ok++;
        s_ec.pub_fail_streak = 0U;
        ec600m_q_pop();
        break;

    case EC600M_EV_ACK_ERR:
    case EC600M_EV_TIMEOUT:
        s_ec.pub_err++;
        s_ec.pub_fail_streak++;
        ec600m_q_pop();
        EC_LOG("[CELL] 发布失败（%s），连续 %u 次\r\n",
               (ev == EC600M_EV_TIMEOUT) ? "超时" : "模块回错",
               (unsigned)s_ec.pub_fail_streak);
        if (s_ec.pub_fail_streak >= EC600M_PUB_FAIL_MAX)
        {
            ec600m_goto_error("发布连续失败");
        }
        break;

    default:
        break;
    }
}

/* ================== 主状态机 ================== */
static void ec600m_state_at(void)
{
    if (s_ec.got_ok)
    {
        ec600m_enter(CELL_ST_NET);
        /* 先请求一次 GPRS 附着（已附着时模块回 ERROR，忽略；随后靠 CGATT? 确认） */
        ec600m_send("AT+CGATT=1\r\n");
        s_ec.t_net_poll = Board_Millis();
        s_ec.t_qninfo = Board_Millis();
        return;
    }
    if (ec600m_elapsed(s_ec.t_tx) >= EC600M_AT_RETRY_MS)
    {
        ec600m_send("AT\r\n");
    }
    if (ec600m_elapsed(s_ec.t_enter) >= EC600M_AT_TIMEOUT_MS)
    {
        ec600m_goto_error("AT 无响应");
    }
}

static void ec600m_state_net(void)
{
    uint32_t now;

    if (ec600m_elapsed(s_ec.t_enter) >= EC600M_NET_TIMEOUT_MS)
    {
        ec600m_goto_error("注网超时");
        return;
    }
    now = Board_Millis();
    if ((uint32_t)(now - s_ec.t_net_poll) < EC600M_NET_POLL_MS)
    {
        return;
    }
    s_ec.t_net_poll = now;
    if ((uint32_t)(now - s_ec.t_qninfo) >= EC600M_NET_QNWINFO_MS)
    {
        s_ec.t_qninfo = now;
        ec600m_send("AT+QNWINFO\r\n");
    }
    else
    {
        ec600m_send("AT+CGATT?\r\n");
    }
}

static void ec600m_task_state(void)
{
    switch (s_ec.st)
    {
    case CELL_ST_IDLE:
        if (ec600m_elapsed(s_ec.t_enter) >= EC600M_BOOT_MS)
        {
            ec600m_enter(CELL_ST_AT);
            ec600m_send("AT\r\n");
        }
        break;

    case CELL_ST_AT:
        ec600m_state_at();
        break;

    case CELL_ST_NET:
        ec600m_state_net();
        break;

    case CELL_ST_OPEN:
        if (ec600m_elapsed(s_ec.t_enter) >= EC600M_OPEN_TIMEOUT_MS)
        {
            ec600m_goto_error("QMTOPEN 超时");
        }
        else if (ec600m_tx_idle()) /* 上一条指令吐完了才发下一条 */
        {
            char cmd[EC600M_CMD_MAX];

            if (s_ec.open_step == 0U)
            {
                /* 照抄官方：recv/mode 自动接收 */
                if (ec600m_send("AT+QMTCFG=\"recv/mode\",0,0,1\r\n"))
                {
                    s_ec.open_step = 1U;
                }
            }
            else if (s_ec.open_step == 1U)
            {
                /* 照抄官方：60s 心跳 */
                if (ec600m_send("AT+QMTCFG=\"keepalive\",0,60\r\n"))
                {
                    s_ec.open_step = 2U;
                }
            }
            else if (s_ec.open_step == 2U)
            {
                if (ec600m_build_open(cmd, (uint16_t)sizeof(cmd)) == 0U)
                {
                    ec600m_goto_error("QMTOPEN 组包失败");
                }
                else if (ec600m_send(cmd))
                {
                    s_ec.open_step = 3U;
                }
            }
            else
            {
                /* open_step == 3：指令已发完，等 +QMTOPEN: 0,0 应答 */
            }
        }
        break;

    case CELL_ST_CONN:
        if (ec600m_elapsed(s_ec.t_enter) >= EC600M_CONN_TIMEOUT_MS)
        {
            ec600m_goto_error("QMTCONN 超时");
        }
        break;

    case CELL_ST_SUB:
        if (ec600m_elapsed(s_ec.t_enter) >= EC600M_SUB_TIMEOUT_MS)
        {
            ec600m_goto_error("QMTSUB 超时");
        }
        break;

    case CELL_ST_READY:
        /* READY 靠 URC 推动：+QMTRECV 在 dispatch 里、断链在 +QMTSTAT 里 */
        break;

    case CELL_ST_ERROR:
        if (ec600m_elapsed(s_ec.t_enter) >= CELL_RECONNECT_MS)
        {
            ec600m_enter(CELL_ST_AT);
            ec600m_send("AT\r\n");
            EC_LOG("[CELL] 重连中：重新探活模块\r\n");
        }
        break;

    default:
        ec600m_enter(CELL_ST_IDLE);
        break;
    }
}

/* ================== 对外接口（给 cell.c 调）================== */
void Ec600m_Init(void)
{
    uint32_t now;

    memset(&s_ec, 0, sizeof(s_ec));
    now = Board_Millis();
    s_ec.st = CELL_ST_IDLE;
    s_ec.t_enter = now;
    s_ec.t_tx = now;
    s_ec.t_net_poll = now;
    s_ec.t_qninfo = now;
    s_ec.t_pub = now;
    s_ec.pub = EC600M_PUB_IDLE;

    /* 先硬复位模组：官方 Init_4G() 是 PE11 高 50ms→低 50ms 再等 5s 冷启动。
       没有这一步时，模组死机/上电乱码后只能靠整板断电恢复。 */
    Board_ModuleReset(BOARD_MODULE_4G);

    /* 上电前留在缓冲里的旧字节（模块上电乱码 / 上一次调试残留）全丢掉 */
    Uart_FlushRx(CELL_UART_CH);
    EC_LOG("[CELL] EC600M 后端初始化：UART4(PC10/PC11) 115200，%s:%s\r\n",
           CELL_MQTT_HOST, CELL_MQTT_PORT);
}

void Ec600m_Task(void)
{
    ec600m_pump_rx();         /* 1) 收字节、拆行、认 URC（可能顺带排指令进发送缓冲）*/
    ec600m_publish_service(); /* 2) 推发布队列（把 payload 分片排进发送缓冲）*/
    ec600m_tx_service();      /* 3) 发送缓冲每轮最多吐 16 字节（阻塞 ≈1.4ms）*/
    ec600m_task_state();      /* 4) 推进一格状态机（含超时判；发指令前先看缓冲空没空）*/
}

bool Ec600m_Ready(void)
{
    return (s_ec.st == CELL_ST_READY);
}

bool Ec600m_Publish(const char *json)
{
    uint16_t len;

    if (json == NULL)
    {
        return false;
    }
    if (s_ec.st != CELL_ST_READY)
    {
        return false; /* 未就绪：调用方下一轮再试，不算失败 */
    }
    len = (uint16_t)strlen(json);
    if (!ec600m_json_len_ok(len))
    {
        s_ec.pub_err++;
        EC_LOG("[CELL] 上行 JSON 长度非法（%u，上限 %u）\r\n",
               (unsigned)len, (unsigned)(CELL_RX_JSON_MAX - 1U));
        return false;
    }
    if (s_ec.q_cnt >= (uint8_t)EC600M_PUB_DEPTH)
    {
        return false; /* 队列满 */
    }
    memcpy(s_ec.q[s_ec.q_tail], json, (size_t)len);
    s_ec.q[s_ec.q_tail][len] = '\0';
    s_ec.q_len[s_ec.q_tail] = len;
    s_ec.q_tail = (uint8_t)((s_ec.q_tail + 1U) % EC600M_PUB_DEPTH);
    s_ec.q_cnt++;
    return true;
}

void Ec600m_SetDownlink(cell_downlink_cb_t cb)
{
    s_ec.cb = cb;
}

static const char *const s_state_str[] =
{
    "IDLE",  /* CELL_ST_IDLE  */
    "AT",    /* CELL_ST_AT    */
    "NET",   /* CELL_ST_NET   */
    "OPEN",  /* CELL_ST_OPEN  */
    "CONN",  /* CELL_ST_CONN  */
    "SUB",   /* CELL_ST_SUB   */
    "READY", /* CELL_ST_READY */
    "ERR"    /* CELL_ST_ERROR */
};

const char *Ec600m_StateStr(void)
{
    uint32_t idx = (uint32_t)s_ec.st;

    if (idx >= (sizeof(s_state_str) / sizeof(s_state_str[0])))
    {
        return "?";
    }
    return s_state_str[idx];
}

void Ec600m_Stats(uint32_t *ok, uint32_t *err)
{
    if (ok != NULL)
    {
        *ok = s_ec.pub_ok;
    }
    if (err != NULL)
    {
        *err = s_ec.pub_err;
    }
}

/* ================== 自检：纯逻辑，不碰串口 ================== */
/**
  * 函    数：AT 组包文本自检
  * 返 回 值：0 通过；非 0 失败
  */
static int ec600m_test_build(void)
{
    char cmd[EC600M_CMD_MAX];
    uint16_t n;

    /* --- QMTOPEN：host/port 必须原样插进去，端口不能带引号 --- */
    memset(cmd, 0, sizeof(cmd));
    n = ec600m_build_open(cmd, (uint16_t)sizeof(cmd));
    if ((n == 0U) || !EC_PREFIX_IS(cmd, "AT+QMTOPEN=0,\""))
    {
        return 1;
    }
    if ((strstr(cmd, CELL_MQTT_HOST) == NULL) || (strstr(cmd, CELL_MQTT_PORT) == NULL))
    {
        return 1;
    }
    if ((cmd[n - 2U] != '\r') || (cmd[n - 1U] != '\n'))
    {
        return 1;
    }

    /* --- QMTCONN：clientid / user / pass 三元组顺序不能错 --- */
    memset(cmd, 0, sizeof(cmd));
    n = ec600m_build_conn(cmd, (uint16_t)sizeof(cmd));
    if ((n == 0U) || !EC_PREFIX_IS(cmd, "AT+QMTCONN=0,\""))
    {
        return 1;
    }
    if ((strstr(cmd, CELL_MQTT_CLIENT_ID) == NULL) ||
        (strstr(cmd, CELL_MQTT_USER) == NULL) ||
        (strstr(cmd, CELL_MQTT_PASS) == NULL))
    {
        return 1;
    }

    /* --- QMTSUB：主题 + QoS --- */
    memset(cmd, 0, sizeof(cmd));
    n = ec600m_build_sub(cmd, (uint16_t)sizeof(cmd));
    if ((n == 0U) || !EC_PREFIX_IS(cmd, "AT+QMTSUB=0,1,\""))
    {
        return 1;
    }
    /* 自检必须对着组包实际产物断言：ec600m_build_sub 用 QoS=0（见 :372-374） */
    if ((strstr(cmd, CELL_MQTT_SUB_TOPIC) == NULL) ||
        (strstr(cmd, "\",0\r\n") == NULL))
    {
        return 1;
    }

    /* --- QMTPUB：第一步只带主题，不能把 payload 塞进长参数（别走 QMTPUBEX）--- */
    memset(cmd, 0, sizeof(cmd));
    n = ec600m_build_pub(cmd, (uint16_t)sizeof(cmd));
    if ((n == 0U) || !EC_PREFIX_IS(cmd, "AT+QMTPUB=0,0,0,0,\""))
    {
        return 1;
    }
    if (strstr(cmd, CELL_MQTT_PUB_TOPIC) == NULL)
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
  * 函    数：发布两步的中间态自检
  */
static int ec600m_test_pub_fsm(void)
{
    /* 第一步：等到 '>' 才允许发 payload */
    if (ec600m_pub_next(EC600M_PUB_WAIT_PROMPT, EC600M_EV_PROMPT) != EC600M_PUB_SENDING)
    {
        return 2;
    }
    /* 等 '>' 超时 → 放弃这一包，回 IDLE */
    if (ec600m_pub_next(EC600M_PUB_WAIT_PROMPT, EC600M_EV_TIMEOUT) != EC600M_PUB_IDLE)
    {
        return 2;
    }
    /* 没等到 '>' 就收到 OK/ERROR，不许跳步 */
    if (ec600m_pub_next(EC600M_PUB_WAIT_PROMPT, EC600M_EV_ACK_OK) != EC600M_PUB_WAIT_PROMPT)
    {
        return 2;
    }
    /* 第二步：payload+0x1A 发完 → 等 +QMTPUB 结果 */
    if (ec600m_pub_next(EC600M_PUB_SENDING, EC600M_EV_TX_DONE) != EC600M_PUB_WAIT_RESULT)
    {
        return 2;
    }
    /* 结果 0 → 完成；错误码 → 完成（出错分支由调用方计数） */
    if (ec600m_pub_next(EC600M_PUB_WAIT_RESULT, EC600M_EV_ACK_OK) != EC600M_PUB_IDLE)
    {
        return 2;
    }
    if (ec600m_pub_next(EC600M_PUB_WAIT_RESULT, EC600M_EV_ACK_ERR) != EC600M_PUB_IDLE)
    {
        return 2;
    }
    /* 结果没来 → 超时也算收尾，不能永远挂住队列 */
    if (ec600m_pub_next(EC600M_PUB_WAIT_RESULT, EC600M_EV_TIMEOUT) != EC600M_PUB_IDLE)
    {
        return 2;
    }
    /* 乱序事件不许把 WAIT_RESULT 推走 */
    if (ec600m_pub_next(EC600M_PUB_WAIT_RESULT, EC600M_EV_PROMPT) != EC600M_PUB_WAIT_RESULT)
    {
        return 2;
    }
    return 0;
}

/**
  * 函    数：+QMTRECV 行解析自检（含转义引号还原）
  */
static int ec600m_test_parse_recv(void)
{
    char line[EC600M_CMD_MAX];
    char out[CELL_RX_JSON_MAX];
    int n;

    /* 典型下行：主题 + 声明长度 + 转义引号的 JSON
       → {"com0":"1"}   （长度按还原后的字节算，模块口径可能不同，这里不参与判断） */
    snprintf(line, sizeof(line),
             "+QMTRECV: 0,7,\"%s\",22,\"{\\\"com0\\\":\\\"1\\\"}\"",
             CELL_MQTT_SUB_TOPIC);
    memset(out, 0, sizeof(out));
    n = ec600m_parse_recv(line, out, (uint16_t)sizeof(out));
    if (n <= 0)
    {
        return 3;
    }
    if (strcmp(out, "{\"com0\":\"1\"}") != 0)
    {
        return 3;
    }
    if ((uint16_t)n != (uint16_t)strlen("{\"com0\":\"1\"}"))
    {
        return 3;
    }

    /* 不是 +QMTRECV 的行必须识别成「不是下行」而不是硬解析 */
    if (ec600m_parse_recv("+QMTOPEN: 0,0", out, (uint16_t)sizeof(out)) >= 0)
    {
        return 3;
    }
    /* 没有主题引号的行也应报错，不能返回垃圾 */
    if (ec600m_parse_recv("+QMTRECV: 0,1,abc", out, (uint16_t)sizeof(out)) >= 0)
    {
        return 3;
    }
    return 0;
}

/**
  * 函    数：转义还原自检
  */
static int ec600m_test_unescape(void)
{
    char out[64];
    int n;

    /* 源串：a\"b\\c  →  还原 a"b\c */
    n = ec600m_unescape("a\\\"b\\\\c", 7U, out, (uint16_t)sizeof(out));
    if (n != 5)
    {
        return 4;
    }
    if (strcmp(out, "a\"b\\c") != 0)
    {
        return 4;
    }

    /* 缓冲区不够必须报错，不能越界写 */
    if (ec600m_unescape("abcdef", 6U, out, 4U) >= 0)
    {
        return 4;
    }
    return 0;
}

/**
  * 函    数：长度上限自检（组包缓冲与 payload 上限）
  */
static int ec600m_test_limits(void)
{
    uint16_t i;
    uint16_t len;
    char out[CELL_RX_JSON_MAX];
    const char *pre = "+QMTRECV: 0,1,\"t\",300,\"";

    /* 1) 上行长度：CELL_RX_JSON_MAX-1 可入队、CELL_RX_JSON_MAX 必须拒 */
    if (!ec600m_json_len_ok((uint16_t)(CELL_RX_JSON_MAX - 1U)))
    {
        return 5;
    }
    if (ec600m_json_len_ok((uint16_t)CELL_RX_JSON_MAX))
    {
        return 5;
    }
    if (ec600m_json_len_ok(0U))
    {
        return 5;
    }

    /* 2) 组包缓冲给 1 字节时必须失败（不能写出界） */
    {
        char tiny[1];
        if (ec600m_build_pub(tiny, (uint16_t)sizeof(tiny)) != 0U)
        {
            return 5;
        }
    }

    /* 3) 下行 payload 超过 CELL_RX_JSON_MAX-1 必须解析失败，不能截断后当成功 */
    len = (uint16_t)strlen(pre);
    memcpy(s_self_line, pre, (size_t)len);
    for (i = 0U; i < 300U; i++)
    {
        s_self_line[len + i] = 'a';
    }
    s_self_line[len + 300U] = '"';
    s_self_line[len + 301U] = '\0';
    if (ec600m_parse_recv(s_self_line, out, (uint16_t)sizeof(out)) >= 0)
    {
        return 5;
    }
    return 0;
}

int Ec600m_SelfTest(void)
{
    int rc;

    rc = ec600m_test_build();
    if (rc != 0)
    {
        return rc;
    }
    rc = ec600m_test_pub_fsm();
    if (rc != 0)
    {
        return rc;
    }
    rc = ec600m_test_parse_recv();
    if (rc != 0)
    {
        return rc;
    }
    rc = ec600m_test_unescape();
    if (rc != 0)
    {
        return rc;
    }
    return ec600m_test_limits();
}
