/**
  * ZigBee（E18 模块，0x55 二进制帧 + ZCL 透传）：非阻塞入网 + 收发
  *
  * 官方依据：实验 9-2 HARDWARE/ZIGBEE/zigbee.c（UTF-8 副本在 .tmp_ref_utf8/）
  *
  * 帧格式逐字节照抄例程（zigbee.c:13、45~53、189~193、336~339）：
  *   0x55 | len | payload | chk
  *   payload = CmdType + CmdCode + CmdData
  *   len     = payload 长度 + 1（末字节 chk 也算在 len 里）
  *   chk     = payload 全部字节异或（CmdType/CmdCode/CmdData 都算，0x55 和 len 不算）
  *
  * 例程是「while 等应答 + 最多 20 次重试 + delay_ms」的阻塞写法，
  * 本文件改成「发命令 → 记时刻 → 每圈 Zigbee_Task 查超时重发」的状态机。
  */
#include "zigbee.h"
#include "board.h"
#include <string.h>
#include <stdio.h>

/* ==================== 私有常量 ==================== */

/* 帧头字节 */
#define ZG_HEAD                 0x55U
/* payload 长度下限：CmdType + CmdCode + chk（读状态 55 03 00 00 00 即此最小值） */
#define ZG_PAYLOAD_MIN          2U
/* payload 长度上限：ZCL 帧头 14 + 用户数据 64 + chk */
#define ZG_PAYLOAD_MAX          96U
/* 收帧缓冲：帧头 + len + payload */
#define ZG_FRAME_MAX            (2U + ZG_PAYLOAD_MAX)
/* ZCL 发送/上报帧头字节数（例程 zigbee.c:318~331） */
#define ZG_ZCL_HDR              14U

/* 等应答超时与重发次数（例程 200ms×20 次改小，避免空等太久） */
#define ZG_ACK_TIMEOUT_MS       300U
#define ZG_ACK_RETRY_MAX        3U
/* Init 后等模块稳定（模块已由 RadioLink 复位完） */
#define ZG_SETTLE_MS            100U
/* 引导序列失败后整轮重来的间隔 */
#define ZG_RETRY_MS             1000U
/* 重试太多后放慢到 5s 一轮，别把串口刷满 */
#define ZG_RETRY_SLOW_MS        5000U
#define ZG_RETRY_SLOW_AFTER     20U
/* 入网期间读状态周期、入网总窗口 */
#define ZG_POLL_MS              10000U
#define ZG_JOIN_WINDOW_MS       60000U
/* 已入网后健康检查周期 */
#define ZG_HEALTH_MS            30000U
/* 发送队列出队间隔 */
#define ZG_TX_GAP_MS            20U
/* 半帧静默超时：超过就丢掉等下一个 0x55 */
#define ZG_RX_GAP_MS            300U
/* 每圈最多搬几批，防止上游灌数据钉死主循环 */
#define ZG_RX_CHUNK             32U
#define ZG_RX_LOOP_MAX          4U
/* 命令类型/命令码（例程 zigbee.c:186~187、318~319、354） */
#define ZG_TYPE_CMD             0x00U
#define ZG_TYPE_ZCL_SEND        0x02U
#define ZG_TYPE_NODE_EVT        0x80U
#define ZG_TYPE_ZCL_RPT         0x82U
#define ZG_CODE_READ_STATUS     0x00U
#define ZG_CODE_SET_DEVTYPE     0x05U
#define ZG_CODE_SET_PANID       0x08U
#define ZG_CODE_OPEN_JOIN       0x02U
#define ZG_CODE_LEAVE           0x04U

/* 错误摘要缓冲、Info 缓冲 */
#define ZG_ERR_MAX              24U
#define ZG_INFO_MAX             96U

/* 例程原始命令帧（zigbee.c:14、16），其余命令按 payload 现算校验 */
static const uint8_t s_frame_read_status[5] = {0x55, 0x03, 0x00, 0x00, 0x00};
static const uint8_t s_frame_open_join[5]   = {0x55, 0x03, 0x00, 0x02, 0x02};

/* ==================== 私有类型 ==================== */

typedef enum
{
    ZG_ST_IDLE = 0,
    ZG_ST_SETTLE,       /* 等模块稳定 / 失败后整轮重来 */
    ZG_ST_STATUS,       /* 读模块状态 */
    ZG_ST_DEVTYPE,      /* 设设备角色 */
    ZG_ST_PANID,        /* 设 PANID */
    ZG_ST_OPENJOIN,     /* 开配网窗口 */
    ZG_ST_WAITJOIN,     /* 等入网：10s 读一次状态，60s 补开窗口 */
    ZG_ST_READY         /* 已入网 */
} zg_state_t;

/* 收帧解析状态：半帧、粘包、乱码重同步都靠它 */
typedef struct
{
    uint8_t  buf[ZG_FRAME_MAX];
    uint16_t idx;           /* 已收字节数 */
    uint8_t  in_frame;      /* 1 = 正在拼一帧 */
    uint32_t last_ms;       /* 最后一个字节的时刻 */
    uint16_t noise;         /* 帧外丢掉的非 0x55 字节数 */
    uint16_t crc_err;       /* 校验错的帧数 */
} zg_parser_t;

/* 一条命令的等待状态 */
typedef struct
{
    uint8_t  frame[ZG_FRAME_MAX];
    uint8_t  len;
    uint8_t  type;
    uint8_t  code;
    uint8_t  active;        /* 1 = 在等应答 */
    uint8_t  ok;            /* 1 = 应答已到（待消费） */
    uint8_t  fail;          /* 1 = 重试用尽（待消费） */
    uint8_t  retry;
    uint32_t tick;
} zg_cmd_t;

/* 发送队列条目 */
typedef struct
{
    uint16_t dst;
    uint8_t  len;
    uint8_t  data[ZIGBEE_USER_MAX];
} zg_txq_t;

/* ==================== 运行状态 ==================== */

static struct
{
    zg_state_t state;
    uint32_t   tick;            /* 状态间隔 / 稳定延时基准 */
    uint32_t   settle_ms;       /* 本次 SETTLE 要等多久 */
    uint32_t   join_tick;       /* 入网窗口起点 */
    uint32_t   poll_tick;       /* 读状态周期基准 */
    uint8_t    poll_now;        /* 1 = 下一圈立刻读一次状态 */
    uint8_t    rejoined;        /* 1 = 60s 超时后已补发过配网 */
    uint8_t    join_opened;     /* 1 = 本轮已成功开过配网窗口 */
    uint8_t    retry;           /* 整轮重试次数 */

    uint8_t    dev_type;        /* 期望设备角色 */
    uint16_t   panid;           /* 期望 PANID */
    uint16_t   dst;             /* 目标短地址，默认广播 */

    uint8_t    net_status;      /* 模块上报的网络状态 */
    uint8_t    cur_dev_type;    /* 模块读回的设备角色 */
    uint8_t    channel;         /* 读回信道 */
    uint16_t   cur_panid;       /* 读回 PANID */
    uint16_t   short_addr;      /* 读回本机短地址 */
    uint8_t    mac[8];          /* 读回 MAC */

    zg_parser_t rx;
    zg_cmd_t    cmd;
    zg_txq_t    txq[ZIGBEE_TXQ_DEPTH];
    uint8_t     q_head;
    uint8_t     q_tail;
    uint8_t     q_cnt;
    uint32_t    tx_tick;

    uint8_t     tx[ZG_FRAME_MAX];   /* 组帧暂存区 */

    void      (*cb)(const uint8_t *data, uint16_t len);

    uint32_t    tx_ok;
    uint32_t    tx_drop;
    uint16_t    rx_frames;
    uint16_t    rx_gap;         /* 半帧超时丢弃次数 */
    uint16_t    rpt_short;      /* 0x82 帧太短、拆不出数据 */
    uint16_t    node_evt;       /* 0x80 节点变更通知次数 */

    char        err[ZG_ERR_MAX];
    char        info[ZG_INFO_MAX];
} s_zg;

/* ==================== 内部函数声明 ==================== */

static uint8_t  zg_xor8(const uint8_t *buf, uint16_t len);
static uint16_t zg_make_frame(uint8_t *out, const uint8_t *payload, uint16_t plen);
static uint16_t zg_build_devtype(uint8_t type);
static uint16_t zg_build_panid(uint16_t pan);
static uint16_t zg_build_leave(void);
static uint16_t zg_build_zcl(uint16_t dst, const uint8_t *data, uint8_t len);

static uint8_t  zg_parse_feed(zg_parser_t *ps, uint8_t b);
static void     zg_dispatch(void);
static void     zg_parse_status(const uint8_t *p, uint8_t len);
static void     zg_handle_report(const uint8_t *p, uint8_t len);

static void     zg_send_raw(uint16_t flen);
static void     zg_cmd_send(uint16_t flen, uint8_t type, uint8_t code);
static void     zg_cmd_poll(void);
static uint8_t  zg_cmd_idle(void);
static int8_t   zg_cmd_result(void);
static void     zg_send_read_status(void);

static void     zg_set_state(zg_state_t st);
static void     zg_fail(const char *what);
static void     zg_after_status(void);
static void     zg_enter_waitjoin(void);
static void     zg_enter_ready(void);
static void     zg_step(void);
static void     zg_rx_poll(void);
static void     zg_txq_poll(void);

/* ==================== 校验与组帧 ==================== */

/**
  * 函    数：算 payload 的异或校验（含 CmdType/CmdCode/CmdData，不含帧头与 len）
  * 参    数：buf 起始地址；len 字节数
  * 返 回 值：异或结果
  */
static uint8_t zg_xor8(const uint8_t *buf, uint16_t len)
{
    uint8_t  v = 0x00U;
    uint16_t i;

    for (i = 0; i < len; i++)
    {
        v ^= buf[i];
    }
    return v;
}

/**
  * 函    数：按 0x55 帧格式组一帧：帧头 + len + payload + 校验
  * 参    数：out 输出缓冲（至少 plen+3 字节）；payload 命令内容；plen 其长度
  * 返 回 值：整帧字节数
  */
static uint16_t zg_make_frame(uint8_t *out, const uint8_t *payload, uint16_t plen)
{
    out[0] = ZG_HEAD;
    out[1] = (uint8_t)(plen + 1U);
    memcpy(&out[2], payload, plen);
    out[2 + plen] = zg_xor8(payload, plen);
    return (uint16_t)(plen + 3U);
}

/**
  * 函    数：组「设设备角色」帧（例程 zigbee.c:184~194）
  * 参    数：type 0 协调器 / 1 路由器 / 2 终端 / 3 休眠终端
  * 返 回 值：整帧字节数，内容在 s_zg.tx
  */
static uint16_t zg_build_devtype(uint8_t type)
{
    uint8_t p[3];

    p[0] = 0x00U;
    p[1] = ZG_CODE_SET_DEVTYPE;
    p[2] = type;
    return zg_make_frame(s_zg.tx, p, 3U);
}

/**
  * 函    数：组「设 PANID」帧（例程 zigbee.c:272~282，PANID 高字节在前）
  * 参    数：pan 网络 PANID
  * 返 回 值：整帧字节数，内容在 s_zg.tx
  */
static uint16_t zg_build_panid(uint16_t pan)
{
    uint8_t p[4];

    p[0] = 0x00U;
    p[1] = ZG_CODE_SET_PANID;
    p[2] = (uint8_t)((pan >> 8) & 0xFFU);
    p[3] = (uint8_t)(pan & 0xFFU);
    return zg_make_frame(s_zg.tx, p, 4U);
}

/**
  * 函    数：组「退网」帧（例程 zigbee.c:450~460，带当前 PANID 与信道）
  * 参    数：无
  * 返 回 值：整帧字节数，内容在 s_zg.tx
  */
static uint16_t zg_build_leave(void)
{
    uint8_t p[6];

    p[0] = 0x00U;
    p[1] = ZG_CODE_LEAVE;
    p[2] = 0x01U;                                  /* mode = 执行退出网络 */
    p[3] = (uint8_t)((s_zg.cur_panid >> 8) & 0xFFU);
    p[4] = (uint8_t)(s_zg.cur_panid & 0xFFU);
    p[5] = s_zg.channel;
    return zg_make_frame(s_zg.tx, p, 6U);
}

/**
  * 函    数：组 ZCL 透传发送帧（例程 zigbee.c:313~339，14 字节帧头 + 用户数据）
  * 参    数：dst 目标短地址；data 用户数据；len 长度
  * 返 回 值：整帧字节数，内容在 s_zg.tx
  */
static uint16_t zg_build_zcl(uint16_t dst, const uint8_t *data, uint8_t len)
{
    uint8_t *p = &s_zg.tx[2];
    uint16_t n = 0;

    if (len > ZIGBEE_USER_MAX)
    {
        len = (uint8_t)ZIGBEE_USER_MAX;
    }

    p[n++] = ZG_TYPE_ZCL_SEND;                      /* CmdType */
    p[n++] = 0x0FU;                                 /* CmdCode ZCL_CMD */
    p[n++] = 0x00U;                                 /* EP_idx + sendMode */
    p[n++] = (uint8_t)(dst & 0xFFU);                /* 目标短地址低字节在前 */
    p[n++] = (uint8_t)((dst >> 8) & 0xFFU);
    p[n++] = 0x01U;                                 /* dstEP */
    p[n++] = 0x00U;                                 /* seq */
    p[n++] = 0x00U;                                 /* direction */
    p[n++] = 0x08U;                                 /* clusterID 0xFC08 低字节 */
    p[n++] = 0xFCU;                                 /* clusterID 高字节 */
    p[n++] = 0x00U;                                 /* manufacturer code 低 */
    p[n++] = 0x20U;                                 /* manufacturer code 高 */
    p[n++] = 0x00U;                                 /* ack mode */
    p[n++] = 0x00U;                                 /* extData cmdID */
    memcpy(&p[n], data, len);
    n += len;
    p[n] = zg_xor8(p, n);
    n++;
    s_zg.tx[0] = ZG_HEAD;
    s_zg.tx[1] = (uint8_t)n;
    return (uint16_t)(n + 2U);
}

/* ==================== 收帧解析 ==================== */

/**
  * 函    数：往解析器喂一个字节，拼满一帧且校验通过时返回 1
  * 参    数：ps 解析器状态；b 收到的字节
  * 返 回 值：1 = ps->buf 里是一整帧（长度 2+buf[1]）
  */
static uint8_t zg_parse_feed(zg_parser_t *ps, uint8_t b)
{
    uint8_t len;

    if (ps->in_frame == 0U)
    {
        if (b != ZG_HEAD)
        {
            ps->noise++;
            return 0U;
        }
        ps->buf[0] = b;
        ps->idx = 1U;
        ps->in_frame = 1U;
        return 0U;
    }

    if (ps->idx == 1U)
    {
        if (b == ZG_HEAD)
        {
            return 0U;                              /* 连发两个帧头，后一个当新帧头 */
        }
        if ((b < ZG_PAYLOAD_MIN) || (b > ZG_PAYLOAD_MAX))
        {
            ps->in_frame = 0U;                      /* 长度非法：丢到下一个 0x55 */
            ps->idx = 0U;
            return 0U;
        }
        ps->buf[1] = b;
        ps->idx = 2U;
        return 0U;
    }

    if (ps->idx >= ZG_FRAME_MAX)
    {
        ps->in_frame = 0U;
        ps->idx = 0U;
        return 0U;
    }

    ps->buf[ps->idx++] = b;
    if (ps->idx < (uint16_t)(2U + ps->buf[1]))
    {
        return 0U;
    }

    len = ps->buf[1];
    ps->in_frame = 0U;
    ps->idx = 0U;
    if (zg_xor8(&ps->buf[2], len) != 0U)
    {
        ps->crc_err++;
        return 0U;                                  /* 整帧丢，等下一个 0x55 */
    }
    return 1U;
}

/**
  * 函    数：解析「读状态」应答，刷新网络状态/角色/MAC/PANID/信道/短地址
  * 参    数：p payload 起点（CmdType 处）；len payload 长度（含 chk）
  * 返 回 值：无
  */
static void zg_parse_status(const uint8_t *p, uint8_t len)
{
    if (len < 5U)
    {
        return;
    }

    s_zg.net_status   = p[2];
    s_zg.cur_dev_type = p[3];

    if (len >= 18U)
    {
        memcpy(s_zg.mac, &p[4], 8U);
        s_zg.channel    = p[12];
        s_zg.cur_panid  = (uint16_t)(((uint16_t)p[13] << 8) | p[14]);
        s_zg.short_addr = (uint16_t)(((uint16_t)p[15] << 8) | p[16]);
    }

    if (s_zg.net_status == ZIGBEE_NET_JOINED)
    {
        s_zg.retry = 0;
    }
}

/**
  * 函    数：处理 0x82 ZCL 数据上报：学对端短地址，把用户数据交回调
  * 参    数：p payload 起点；len payload 长度（含 chk）
  * 返 回 值：无
  */
static void zg_handle_report(const uint8_t *p, uint8_t len)
{
    const uint8_t *data;
    uint16_t dlen;

    if (len < (uint8_t)(ZG_ZCL_HDR + 2U))
    {
        s_zg.rpt_short++;
        return;
    }

    if (s_zg.dst == ZIGBEE_ADDR_BCAST)
    {
        s_zg.dst = (uint16_t)(((uint16_t)p[4] << 8) | p[3]);   /* 学到对端就改单播 */
    }

    data = &p[ZG_ZCL_HDR];
    dlen = (uint16_t)(len - ZG_ZCL_HDR - 1U);

    if (s_zg.cb != NULL)
    {
        s_zg.cb(data, dlen);
    }
}

/**
  * 函    数：把一整帧分发出去：异步通知、ZCL 上报、命令应答
  * 参    数：无
  * 返 回 值：无
  */
static void zg_dispatch(void)
{
    const uint8_t *p = &s_zg.rx.buf[2];
    uint8_t len = s_zg.rx.buf[1];
    uint8_t type = p[0];
    uint8_t code = p[1];

    s_zg.rx_frames++;

    if (type == ZG_TYPE_NODE_EVT)                   /* 0x80 节点变更通知：只记数 */
    {
        s_zg.node_evt++;
        return;
    }

    if (type == ZG_TYPE_ZCL_RPT)                    /* 0x82 ZCL 数据上报 */
    {
        zg_handle_report(p, len);
        return;
    }

    if ((type == ZG_TYPE_CMD) && (code == ZG_CODE_READ_STATUS))
    {
        zg_parse_status(p, len);
    }

    if ((s_zg.cmd.active != 0U) && (type == s_zg.cmd.type) && (code == s_zg.cmd.code))
    {
        s_zg.cmd.active = 0U;
        s_zg.cmd.ok = 1U;
    }
}

/* ==================== 命令等待 ==================== */

/**
  * 函    数：把 s_zg.tx 里的帧直接写到串口，不追应答
  * 参    数：flen 整帧字节数
  * 返 回 值：无
  */
static void zg_send_raw(uint16_t flen)
{
    Uart_Write(ZIGBEE_UART_CH, s_zg.tx, flen);
}

/**
  * 函    数：发出 s_zg.tx 里的命令帧并开始等应答
  * 参    数：flen 整帧字节数；type 期望应答类型；code 期望应答命令码
  * 返 回 值：无
  */
static void zg_cmd_send(uint16_t flen, uint8_t type, uint8_t code)
{
    if (flen > ZG_FRAME_MAX)
    {
        return;
    }

    memcpy(s_zg.cmd.frame, s_zg.tx, flen);
    s_zg.cmd.len    = (uint8_t)flen;
    s_zg.cmd.type   = type;
    s_zg.cmd.code   = code;
    s_zg.cmd.active = 1U;
    s_zg.cmd.ok     = 0U;
    s_zg.cmd.fail   = 0U;
    s_zg.cmd.retry  = 0U;
    Uart_Write(ZIGBEE_UART_CH, s_zg.cmd.frame, flen);
    Timer_Reset(&s_zg.cmd.tick);
}

/**
  * 函    数：命令应答超时检查，到点重发，重试用尽置失败
  * 参    数：无
  * 返 回 值：无
  */
static void zg_cmd_poll(void)
{
    if (s_zg.cmd.active == 0U)
    {
        return;
    }
    if (Timer_Expired(&s_zg.cmd.tick, ZG_ACK_TIMEOUT_MS) == 0U)
    {
        return;
    }

    if (s_zg.cmd.retry < ZG_ACK_RETRY_MAX)
    {
        s_zg.cmd.retry++;
        Uart_Write(ZIGBEE_UART_CH, s_zg.cmd.frame, s_zg.cmd.len);
        return;
    }

    s_zg.cmd.active = 0U;
    s_zg.cmd.fail = 1U;
}

/**
  * 函    数：当前没有命令在处理（既没在等、也没有未消费的结果）
  * 参    数：无
  * 返 回 值：1 = 空闲，可以发下一条
  */
static uint8_t zg_cmd_idle(void)
{
    if ((s_zg.cmd.active == 0U) && (s_zg.cmd.ok == 0U) && (s_zg.cmd.fail == 0U))
    {
        return 1U;
    }
    return 0U;
}

/**
  * 函    数：取本步命令结果并清掉标志
  * 参    数：无
  * 返 回 值：0 = 还在等；1 = 应答到了；-1 = 重试用尽
  */
static int8_t zg_cmd_result(void)
{
    if (s_zg.cmd.active != 0U)
    {
        return 0;
    }
    if (s_zg.cmd.ok != 0U)
    {
        s_zg.cmd.ok = 0U;
        return 1;
    }
    if (s_zg.cmd.fail != 0U)
    {
        s_zg.cmd.fail = 0U;
        return -1;
    }
    return 0;
}

/**
  * 函    数：发「读模块状态」命令（55 03 00 00 00）
  * 参    数：无
  * 返 回 值：无
  */
static void zg_send_read_status(void)
{
    memcpy(s_zg.tx, s_frame_read_status, sizeof(s_frame_read_status));
    zg_cmd_send(sizeof(s_frame_read_status), ZG_TYPE_CMD, ZG_CODE_READ_STATUS);
}

/* ==================== 状态机 ==================== */

/**
  * 函    数：切状态并复位状态间隔基准、清掉未结命令
  * 参    数：st 目标状态
  * 返 回 值：无
  */
static void zg_set_state(zg_state_t st)
{
    s_zg.state = st;
    s_zg.cmd.active = 0U;
    s_zg.cmd.ok = 0U;
    s_zg.cmd.fail = 0U;
    s_zg.cmd.retry = 0U;
    Timer_Reset(&s_zg.tick);
}

/**
  * 函    数：记下某一步失败，隔一会儿整轮重来
  * 参    数：what 失败的步骤名
  * 返 回 值：无
  */
static void zg_fail(const char *what)
{
    s_zg.retry++;
    snprintf(s_zg.err, sizeof(s_zg.err), "no ack:%s", what);
    s_zg.settle_ms = (s_zg.retry > ZG_RETRY_SLOW_AFTER) ? ZG_RETRY_SLOW_MS : ZG_RETRY_MS;
    zg_set_state(ZG_ST_SETTLE);
}

/**
  * 函    数：按读回的网络状态决定下一步：已组网直接 ready，否则配置或等入网
  * 参    数：无
  * 返 回 值：无
  */
static void zg_after_status(void)
{
    if (s_zg.net_status == ZIGBEE_NET_JOINED)
    {
        zg_enter_ready();
        return;
    }

    if ((s_zg.join_opened != 0U) || (s_zg.net_status == ZIGBEE_NET_JOINING))
    {
        zg_enter_waitjoin();
        return;
    }

    zg_set_state(ZG_ST_DEVTYPE);
}

/**
  * 函    数：进入等入网：重置 60s 窗口，马上读一次状态
  * 参    数：无
  * 返 回 值：无
  */
static void zg_enter_waitjoin(void)
{
    s_zg.join_tick = Board_Millis();
    s_zg.rejoined = 0U;
    s_zg.poll_now = 1U;
    Timer_Reset(&s_zg.poll_tick);
    zg_set_state(ZG_ST_WAITJOIN);
}

/**
  * 函    数：进入 ready：清错误摘要，排下一次健康检查
  * 参    数：无
  * 返 回 值：无
  */
static void zg_enter_ready(void)
{
    s_zg.retry = 0U;
    s_zg.err[0] = '\0';
    s_zg.poll_now = 0U;
    zg_set_state(ZG_ST_READY);
    Timer_Reset(&s_zg.poll_tick);
}

/**
  * 函    数：非阻塞推进入网状态机（每圈调用，单次耗时微秒级）
  * 参    数：无
  * 返 回 值：无
  */
static void zg_step(void)
{
    switch (s_zg.state)
    {
    case ZG_ST_SETTLE:
        if (Timer_Expired(&s_zg.tick, s_zg.settle_ms) != 0U)
        {
            zg_set_state(ZG_ST_STATUS);
        }
        break;

    case ZG_ST_STATUS:
        if (zg_cmd_idle() != 0U)
        {
            zg_send_read_status();
            break;
        }
        switch (zg_cmd_result())
        {
        case 1:  zg_after_status(); break;
        case -1: zg_fail("status"); break;
        default: break;
        }
        break;

    case ZG_ST_DEVTYPE:
        if (zg_cmd_idle() != 0U)
        {
            zg_cmd_send(zg_build_devtype(s_zg.dev_type), ZG_TYPE_CMD, ZG_CODE_SET_DEVTYPE);
            break;
        }
        switch (zg_cmd_result())
        {
        case 1:  zg_set_state(ZG_ST_PANID); break;
        case -1: zg_fail("devtype"); break;
        default: break;
        }
        break;

    case ZG_ST_PANID:
        if (zg_cmd_idle() != 0U)
        {
            zg_cmd_send(zg_build_panid(s_zg.panid), ZG_TYPE_CMD, ZG_CODE_SET_PANID);
            break;
        }
        switch (zg_cmd_result())
        {
        case 1:  zg_set_state(ZG_ST_OPENJOIN); break;
        case -1: zg_fail("panid"); break;
        default: break;
        }
        break;

    case ZG_ST_OPENJOIN:
        if (zg_cmd_idle() != 0U)
        {
            memcpy(s_zg.tx, s_frame_open_join, sizeof(s_frame_open_join));
            zg_cmd_send(sizeof(s_frame_open_join), ZG_TYPE_CMD, ZG_CODE_OPEN_JOIN);
            break;
        }
        switch (zg_cmd_result())
        {
        case 1:
            s_zg.join_opened = 1U;
            zg_enter_waitjoin();
            break;
        case -1:
            zg_fail("openjoin");
            break;
        default:
            break;
        }
        break;

    case ZG_ST_WAITJOIN:
        if (zg_cmd_idle() == 0U)
        {
            switch (zg_cmd_result())
            {
            case 1:
                if (s_zg.net_status == ZIGBEE_NET_JOINED)
                {
                    zg_enter_ready();
                }
                break;
            case -1:
                snprintf(s_zg.err, sizeof(s_zg.err), "join poll no ack");
                break;
            default:
                break;
            }
            break;
        }
        /* 60s 还没入网：补开一次配网窗口，之后继续慢轮询 */
        if ((s_zg.rejoined == 0U) && (Timer_Timeout(&s_zg.join_tick, ZG_JOIN_WINDOW_MS) != 0U))
        {
            s_zg.rejoined = 1U;
            snprintf(s_zg.err, sizeof(s_zg.err), "join timeout");
            memcpy(s_zg.tx, s_frame_open_join, sizeof(s_frame_open_join));
            zg_send_raw(sizeof(s_frame_open_join));
            break;
        }
        if ((s_zg.poll_now != 0U) || (Timer_Expired(&s_zg.poll_tick, ZG_POLL_MS) != 0U))
        {
            s_zg.poll_now = 0U;
            zg_send_read_status();
            Timer_Reset(&s_zg.poll_tick);           /* 从「发出」重新计时，避免连发两帧 */
        }
        break;

    case ZG_ST_READY:
        if (zg_cmd_idle() == 0U)
        {
            if (zg_cmd_result() == -1)
            {
                snprintf(s_zg.err, sizeof(s_zg.err), "health no ack");
            }
        }
        if (s_zg.net_status != ZIGBEE_NET_JOINED)
        {
            s_zg.join_opened = 1U;
            zg_enter_waitjoin();                    /* 掉网：回到入网窗口 */
            break;
        }
        if ((zg_cmd_idle() != 0U) && (Timer_Expired(&s_zg.poll_tick, ZG_HEALTH_MS) != 0U))
        {
            zg_send_read_status();
        }
        break;

    case ZG_ST_IDLE:
    default:
        break;
    }
}

/* ==================== 收发轮询 ==================== */

/**
  * 函    数：把串口里的字节搬进解析器，整帧到齐就分发
  * 参    数：无
  * 返 回 值：无
  */
static void zg_rx_poll(void)
{
    uint8_t  buf[ZG_RX_CHUNK];
    uint16_t n;
    uint16_t i;
    uint8_t  loop;

    for (loop = 0; loop < ZG_RX_LOOP_MAX; loop++)
    {
        n = Uart_Read(ZIGBEE_UART_CH, buf, (uint16_t)sizeof(buf));
        if (n == 0U)
        {
            break;
        }
        for (i = 0; i < n; i++)
        {
            s_zg.rx.last_ms = Board_Millis();
            if (zg_parse_feed(&s_zg.rx, buf[i]) != 0U)
            {
                zg_dispatch();
            }
        }
    }

    if ((s_zg.rx.in_frame != 0U) && (Timer_Timeout(&s_zg.rx.last_ms, ZG_RX_GAP_MS) != 0U))
    {
        s_zg.rx.in_frame = 0U;
        s_zg.rx.idx = 0U;
        s_zg.rx_gap++;
    }
}

/**
  * 函    数：按 20ms 间隔把发送队列里的帧逐条发出去（避免粘包）
  * 参    数：无
  * 返 回 值：无
  */
static void zg_txq_poll(void)
{
    zg_txq_t *it;
    uint16_t  flen;

    if (s_zg.q_cnt == 0U)
    {
        return;
    }
    if (s_zg.state != ZG_ST_READY)
    {
        return;
    }
    if (Timer_Expired(&s_zg.tx_tick, ZG_TX_GAP_MS) == 0U)
    {
        return;
    }

    it = &s_zg.txq[s_zg.q_head];
    flen = zg_build_zcl(it->dst, it->data, it->len);
    Uart_Write(ZIGBEE_UART_CH, s_zg.tx, flen);

    s_zg.q_head = (uint8_t)((s_zg.q_head + 1U) % ZIGBEE_TXQ_DEPTH);
    s_zg.q_cnt--;
    s_zg.tx_ok++;
}

/* ==================== 对外接口 ==================== */

/**
  * 函    数：清状态并启动入网状态机（模块已复位完，这里再等 100ms）
  * 参    数：无
  * 返 回 值：无
  */
void Zigbee_Init(void)
{
    memset(&s_zg, 0, sizeof(s_zg));

    s_zg.dev_type = ZIGBEE_DEF_DEVTYPE;
    s_zg.panid = ZIGBEE_DEF_PANID;
    s_zg.dst = ZIGBEE_ADDR_BCAST;
    s_zg.net_status = ZIGBEE_NET_NONE;
    s_zg.channel = 0U;
    s_zg.cur_panid = s_zg.panid;
    s_zg.settle_ms = ZG_SETTLE_MS;

    Uart_FlushRx(ZIGBEE_UART_CH);
    zg_set_state(ZG_ST_SETTLE);
}

/**
  * 函    数：非阻塞推进：收帧、命令超时、入网状态机、发送队列
  * 参    数：无
  * 返 回 值：无
  */
void Zigbee_Task(void)
{
    zg_rx_poll();
    zg_cmd_poll();
    zg_step();
    zg_txq_poll();
}

/**
  * 函    数：是否已入网、可收发
  * 参    数：无
  * 返 回 值：true = 状态机到 ready 且模块报已组网
  */
bool Zigbee_Ready(void)
{
    return ((s_zg.state == ZG_ST_READY) && (s_zg.net_status == ZIGBEE_NET_JOINED)) ? true : false;
}

/**
  * 函    数：当前状态短串
  * 参    数：无
  * 返 回 值：静态字符串
  */
const char *Zigbee_StateStr(void)
{
    switch (s_zg.state)
    {
    case ZG_ST_SETTLE:   return "settle";
    case ZG_ST_STATUS:   return "status";
    case ZG_ST_DEVTYPE:  return "devtype";
    case ZG_ST_PANID:    return "panid";
    case ZG_ST_OPENJOIN: return "openjoin";
    case ZG_ST_WAITJOIN: return "join";
    case ZG_ST_READY:    return "ready";
    case ZG_ST_IDLE:
    default:             return "idle";
    }
}

/**
  * 函    数：发一帧用户数据（ZCL，非阻塞入队）
  * 参    数：buf 用户数据；len 长度 1~64
  * 返 回 值：true = 已入队；false = 参数非法或队列满
  */
bool Zigbee_Send(const uint8_t *buf, uint16_t len)
{
    zg_txq_t *it;

    if ((buf == NULL) || (len == 0U))
    {
        return false;
    }
    if (len > ZIGBEE_USER_MAX)
    {
        s_zg.tx_drop++;
        return false;
    }
    if (s_zg.q_cnt >= ZIGBEE_TXQ_DEPTH)
    {
        s_zg.tx_drop++;
        return false;
    }

    it = &s_zg.txq[s_zg.q_tail];
    it->dst = s_zg.dst;
    it->len = (uint8_t)len;
    memcpy(it->data, buf, len);

    s_zg.q_tail = (uint8_t)((s_zg.q_tail + 1U) % ZIGBEE_TXQ_DEPTH);
    s_zg.q_cnt++;
    return true;
}

/**
  * 函    数：挂接收回调（0x82 上报的用户数据）
  * 参    数：cb 回调函数
  * 返 回 值：无
  */
void Zigbee_SetRxHandler(void (*cb)(const uint8_t *data, uint16_t len))
{
    s_zg.cb = cb;
}

/**
  * 函    数：最近一次状态/错误摘要（CLI 用）
  * 参    数：无
  * 返 回 值：静态字符串
  */
const char *Zigbee_Info(void)
{
    snprintf(s_zg.info, sizeof(s_zg.info),
             "st=%s net=%02X dst=%04X pan=%04X ch=%u tx=%u/%u rx=%u %s",
             Zigbee_StateStr(),
             (unsigned)s_zg.net_status,
             (unsigned)s_zg.dst,
             (unsigned)Zigbee_PanId(),
             (unsigned)s_zg.channel,
             (unsigned)s_zg.tx_ok,
             (unsigned)s_zg.tx_drop,
             (unsigned)s_zg.rx_frames,
             s_zg.err);
    return s_zg.info;
}

/* ==================== 扩展接口 ==================== */

/**
  * 函    数：设置设备角色（下次引导流程生效）
  * 参    数：type 0 协调器 / 1 路由器 / 2 终端 / 3 休眠终端
  * 返 回 值：无
  */
void Zigbee_SetDevType(uint8_t type)
{
    s_zg.dev_type = (uint8_t)(type & 0x03U);
}

/**
  * 函    数：设置期望 PANID（下次引导流程生效）
  * 参    数：panid 网络 PANID
  * 返 回 值：无
  */
void Zigbee_SetPanId(uint16_t panid)
{
    s_zg.panid = panid;
}

/**
  * 函    数：当前生效 PANID：已组网用模块读回值，否则用期望值
  * 参    数：无
  * 返 回 值：PANID
  */
uint16_t Zigbee_PanId(void)
{
    if ((s_zg.net_status == ZIGBEE_NET_JOINED) && (s_zg.cur_panid != 0U))
    {
        return s_zg.cur_panid;
    }
    return s_zg.panid;
}

/**
  * 函    数：网络状态原始字节
  * 参    数：无
  * 返 回 值：0x00 已组网 / 0x22 入网中 / 0xFF 未组网
  */
uint8_t Zigbee_NetState(void)
{
    return s_zg.net_status;
}

/**
  * 函    数：下发开配网命令（协调器有效，窗口期由模块固件决定）
  * 参    数：无
  * 返 回 值：0 已下发；-1 已有命令在等应答
  */
int Zigbee_OpenJoin(void)
{
    if (zg_cmd_idle() == 0U)
    {
        return -1;
    }

    memcpy(s_zg.tx, s_frame_open_join, sizeof(s_frame_open_join));
    zg_send_raw(sizeof(s_frame_open_join));
    s_zg.join_opened = 1U;
    return 0;
}

/**
  * 函    数：退网（用读回的 PANID/信道组帧），成功后重新引导
  * 参    数：无
  * 返 回 值：0 已下发；-1 未组网，没有 PANID/信道可用
  */
int Zigbee_LeaveNetwork(void)
{
    if ((s_zg.net_status != ZIGBEE_NET_JOINED) || (s_zg.cur_panid == 0U))
    {
        snprintf(s_zg.err, sizeof(s_zg.err), "leave:no net");
        return -1;
    }

    zg_send_raw(zg_build_leave());

    s_zg.net_status = ZIGBEE_NET_NONE;
    s_zg.join_opened = 0U;
    s_zg.cur_panid = 0U;
    s_zg.short_addr = 0U;
    s_zg.settle_ms = ZG_RETRY_MS;
    snprintf(s_zg.err, sizeof(s_zg.err), "left net");
    zg_set_state(ZG_ST_SETTLE);
    return 0;
}

/**
  * 函    数：设置目标短地址
  * 参    数：addr 目标短地址，0xFFFF 广播
  * 返 回 值：无
  */
void Zigbee_SetDstAddr(uint16_t addr)
{
    s_zg.dst = addr;
}

/**
  * 函    数：当前目标短地址
  * 参    数：无
  * 返 回 值：目标短地址
  */
uint16_t Zigbee_DstAddr(void)
{
    return s_zg.dst;
}

/* ==================== 纯软件自检 ==================== */

#define ZG_CHECK(cond, code)   do { if (!(cond)) { return (code); } } while (0)

/**
  * 函    数：纯软件自检：组包字节、校验、解析往返、半帧/粘包/乱码重同步
  * 参    数：无
  * 返 回 值：0 = 全过；非 0 = 第几项失败
  */
int Zigbee_SelfTest(void)
{
    uint8_t     frame[ZG_FRAME_MAX];
    uint8_t     payload[18];
    zg_parser_t ps;
    uint16_t    flen;
    uint16_t    i;
    uint8_t     hits;
    static const uint8_t want_devtype[6] = {0x55, 0x04, 0x00, 0x05, 0x02, 0x07};
    static const uint8_t want_panid[7]   = {0x55, 0x05, 0x00, 0x08, 0x12, 0x34, 0x2E};

    /* 1 读状态帧必须与例程字节完全一致：55 03 00 00 00 */
    payload[0] = 0x00U;
    payload[1] = 0x00U;
    flen = zg_make_frame(frame, payload, 2U);
    ZG_CHECK(flen == 5U, 1);
    ZG_CHECK(memcmp(frame, s_frame_read_status, 5U) == 0, 1);

    /* 2 设设备角色（type=2）：55 04 00 05 02 07，07 = 00^05^02 */
    flen = zg_build_devtype(2U);
    ZG_CHECK(flen == 6U, 2);
    ZG_CHECK(memcmp(s_zg.tx, want_devtype, 6U) == 0, 2);

    /* 3 设 PANID（0x1234）：55 05 00 08 12 34 2E，2E = 00^08^12^34 */
    flen = zg_build_panid(0x1234U);
    ZG_CHECK(flen == 7U, 3);
    ZG_CHECK(memcmp(s_zg.tx, want_panid, 7U) == 0, 3);

    /* 4 开配网帧必须与例程字节一致：55 03 00 02 02（payload 只有 2 字节，02 是校验） */
    payload[0] = 0x00U;                 /* CmdType */
    payload[1] = 0x02U;                 /* CmdCode，chk = 00^02 = 02 */
    flen = zg_make_frame(frame, payload, 2U);
    ZG_CHECK(flen == 5U, 4);
    ZG_CHECK(memcmp(frame, s_frame_open_join, 5U) == 0, 4);

    /* 5 解析往返：17 字节 payload 的读状态应答能拼出 1 帧 */
    payload[0] = 0x00U;                 /* CmdType */
    payload[1] = 0x00U;                 /* CmdCode */
    payload[2] = ZIGBEE_NET_JOINED;     /* net_status */
    payload[3] = 0x00U;                 /* dev_type 协调器 */
    payload[4] = 0x11U;
    payload[5] = 0x22U;
    payload[6] = 0x33U;
    payload[7] = 0x44U;
    payload[8] = 0x55U;                 /* MAC 里故意放一个 0x55，验证不误判帧头 */
    payload[9] = 0x66U;
    payload[10] = 0x77U;
    payload[11] = 0x88U;
    payload[12] = 0x0FU;                /* channel 15 */
    payload[13] = 0x12U;
    payload[14] = 0x34U;                /* panid 0x1234 */
    payload[15] = 0x56U;
    payload[16] = 0x78U;                /* short addr 0x5678 */
    flen = zg_make_frame(frame, payload, 17U);
    ZG_CHECK(flen == 20U, 5);

    memset(&ps, 0, sizeof(ps));
    hits = 0U;
    for (i = 0; i < 3U; i++)                                   /* 半帧：只喂前 3 字节 */
    {
        hits = (uint8_t)(hits + zg_parse_feed(&ps, frame[i]));
    }
    ZG_CHECK(hits == 0U, 6);
    ZG_CHECK(ps.in_frame == 1U, 6);
    for (i = 3U; i < flen; i++)
    {
        hits = (uint8_t)(hits + zg_parse_feed(&ps, frame[i]));
    }
    ZG_CHECK(hits == 1U, 6);
    ZG_CHECK((ps.buf[1] == 18U) && (ps.buf[2] == 0x00U), 6);

    /* 7 粘包：两帧连发必须出两帧 */
    memset(&ps, 0, sizeof(ps));
    hits = 0U;
    for (i = 0; i < flen; i++)
    {
        hits = (uint8_t)(hits + zg_parse_feed(&ps, frame[i]));
    }
    for (i = 0; i < flen; i++)
    {
        hits = (uint8_t)(hits + zg_parse_feed(&ps, frame[i]));
    }
    ZG_CHECK(hits == 2U, 7);

    /* 8 乱码前缀：AA 00 12 之后照样认出 0x55 帧 */
    memset(&ps, 0, sizeof(ps));
    hits = 0U;
    hits = (uint8_t)(hits + zg_parse_feed(&ps, 0xAAU));
    hits = (uint8_t)(hits + zg_parse_feed(&ps, 0x00U));
    hits = (uint8_t)(hits + zg_parse_feed(&ps, 0x12U));
    for (i = 0; i < flen; i++)
    {
        hits = (uint8_t)(hits + zg_parse_feed(&ps, frame[i]));
    }
    ZG_CHECK(hits == 1U, 8);
    ZG_CHECK(ps.noise == 3U, 8);

    /* 9 坏校验：改末字节必须整帧丢掉，且从后面那帧重新同步 */
    memset(&ps, 0, sizeof(ps));
    hits = 0U;
    frame[flen - 1U] ^= 0xFFU;
    for (i = 0; i < flen; i++)
    {
        hits = (uint8_t)(hits + zg_parse_feed(&ps, frame[i]));
    }
    ZG_CHECK(hits == 0U, 9);
    ZG_CHECK(ps.crc_err == 1U, 9);
    frame[flen - 1U] ^= 0xFFU;
    for (i = 0; i < flen; i++)
    {
        hits = (uint8_t)(hits + zg_parse_feed(&ps, frame[i]));
    }
    ZG_CHECK(hits == 1U, 9);

    /* 10 长度非法：55 01 直接作废，不吞后面的好帧 */
    memset(&ps, 0, sizeof(ps));
    hits = 0U;
    hits = (uint8_t)(hits + zg_parse_feed(&ps, 0x55U));
    hits = (uint8_t)(hits + zg_parse_feed(&ps, 0x01U));
    ZG_CHECK((hits == 0U) && (ps.in_frame == 0U), 10);
    for (i = 0; i < flen; i++)
    {
        hits = (uint8_t)(hits + zg_parse_feed(&ps, frame[i]));
    }
    ZG_CHECK(hits == 1U, 10);

    /* 11 ZCL 组帧：地址低字节在前、帧头 14 字节、用户数据落在偏移 16、校验自洽 */
    flen = zg_build_zcl(0x1234U, (const uint8_t *)"AB", 2U);
    ZG_CHECK(flen == 19U, 11);                                 /* 2 + 14 + 2 + 1 */
    ZG_CHECK(s_zg.tx[0] == 0x55U, 11);
    ZG_CHECK(s_zg.tx[1] == 17U, 11);
    ZG_CHECK((s_zg.tx[2] == 0x02U) && (s_zg.tx[3] == 0x0FU), 11);
    ZG_CHECK((s_zg.tx[5] == 0x34U) && (s_zg.tx[6] == 0x12U), 11);
    ZG_CHECK((s_zg.tx[16] == 'A') && (s_zg.tx[17] == 'B'), 11);
    ZG_CHECK(zg_xor8(&s_zg.tx[2], 17U) == 0U, 11);

    return 0;
}

#undef ZG_CHECK

/* ==================== RadioLink 驱动表 ==================== */

const rl_driver_t RlDrv_Zigbee =
{
    "zigbee",
    Zigbee_Init,
    Zigbee_Task,
    Zigbee_Ready,
    Zigbee_StateStr,
    Zigbee_Send,
    Zigbee_Info,
};
