/**
  * LoRa255（E22-400T22D 兼容 255mesh 固件）：二进制配置 + JSON 透传
  *
  * 2026-12-12 整体重写，作废旧「E22 透传 + $D ASCII 帧」实现。
  * 官方依据：实验 13 节点/网关工程 HARDWARE/LORA/lora.c（已转 UTF-8 对照）
  *
  * 与官方例程的对应关系（逐条说明见文末「与官方实现对照」）：
  *   1. 上电按官方 8 条二进制帧配置模块（ATWR × 7 + ATCI），不再直接透传；
  *   2. 业务数据一律 JSON 原文透传（官方 Module_send_data_MESH() 就是串口直发），
  *      本层不加 \r\n、不加长度头，组包/解析交给 role.c + json_util.c；
  *   3. 配置阶段模块回显只记日志，绝不进业务解析器 —— 二进制帧撞上 JSON
  *      解析器是官方例程最容易踩的坑。
  *
  * 为什么配置要改成状态机而不是官方那种 while 重试：
  *   官方 send_command_and_receive_response() 最多重试 100 次 × 100ms，
  *   模块没插就是 10s 阻塞，看门狗（TPL5010，约 1s）直接复位整板。
  *   这里改成「每 LORA_CFG_GAP_MS 推进一帧」，主循环照跑，最坏 4.6s 后
  *   无条件进 READY 并打 [LORA] cfg no reply，业务继续跑、现场用 CLI
  *   `lora info` 看模块到底回了什么。
  *
  * 与官方字节的已知差异（保留待现场 ATCI 读回确认，不在本文件里改成"自觉得对"的字节）：
  *   官方节点版 Set_Power/Set_Function_Status 第 7 字节是 0x18，网关版与
  *   方案文档 §7.8 是 0x1B。本工程按角色选（LORA_PWR_BYTE）：采集/电机节点 0x18、网关 0x1B，
  *   两者功率/功能状态编码不同（0x1B = 功率码 0 + 中继/串口/休眠位组合），
  *   所以必须靠 ATCI 读回校验，不能只看串口上"设置成功"的打印。
  */
#include "lora.h"
#include "board.h"          /* Board_Millis / Timer_Expired / Timer_Timeout */
#include <string.h>
#include <stdio.h>          /* snprintf：只做内存格式化，不往 stdout 打 */

#if LORA_ENABLE

/* ==================== 本层私有常量 ==================== */

/* 配置帧总数：ATWR 网络 ID/频段/信道/速率/功率/功能状态/回环次数 + ATCI */
#define LORA_CFG_FRAME_NUM      8U
/* 单帧最长字节数（网络 ID 帧 10 字节最长） */
#define LORA_CFG_FRAME_MAX      10U
/* 发送队列深度：一条业务 JSON 的发送耗时 <10ms，深度 2 足够吸收一次突发 */
#define LORA_TXQ_DEPTH          2U
/* ATCI 应答清洗后的缓存，头文件约定最多 64 字节 */
#define LORA_INFO_MAX           64U
/* 发完 ATCI 后等应答的窗口：超时只记日志，仍进 READY（不阻塞业务） */
#define LORA_INFO_TIMEOUT_MS    3000U
/* 一次从 DMA 环形缓冲搬多少字节：115200 下 32B ≈ 2.8ms，主循环足够快 */
#define LORA_RX_CHUNK           32U
/* 每圈最多搬几次，防止上游灌数据时把主循环钉死在收包上 */
#define LORA_RX_LOOP_MAX        4U
/* 十六进制日志每行最多打多少字节（Uart_Printf 只有 100B 缓冲） */
#define LORA_LOG_HEX_MAX        12U

/* ==================== 官方配置帧模板 ==================== */

/**
  * 逐字节照抄官方实验 13 网关版（方案 §7.8）。
  * 第 0 帧后 3 字节是 24bit 网络 ID 占位，发送前按 LORA_NETWORK_ID 填。
  */
static const uint8_t s_cfg_tab[LORA_CFG_FRAME_NUM][LORA_CFG_FRAME_MAX] =
{
    /* 0 网络 ID：41 54 57 52 05 12 <idH> <idM> <idL> 0D（大端，L 在最后） */
    {0x41, 0x54, 0x57, 0x52, 0x05, 0x12, 0x00, 0x00, 0x00, 0x0D},
    /* 1 频段：433MHz */
    {0x41, 0x54, 0x57, 0x52, 0x03, 0x2E, 0x00, 0x0D},
    /* 2 信道：1（0x07 = 信道码 0 << 3 | 0x07） */
    {0x41, 0x54, 0x57, 0x52, 0x03, 0x04, 0x07, 0x0D},
    /* 3 速率：62.5kbps（0x3E 寄存器，值 0x00） */
    {0x41, 0x54, 0x57, 0x52, 0x03, 0x3E, 0x00, 0x0D},
    /* 4 功率：0x00 寄存器，第 7 字节按角色（节点 0x18 / 网关 0x1B） */
    {0x41, 0x54, 0x57, 0x52, 0x03, 0x00, LORA_PWR_BYTE, 0x0D},
    /* 5 功能状态：与官方一致，和上一条字节完全相同 */
    {0x41, 0x54, 0x57, 0x52, 0x03, 0x00, LORA_PWR_BYTE, 0x0D},
    /* 6 回环次数：关闭（0xFF） */
    {0x41, 0x54, 0x57, 0x52, 0x03, 0x1D, 0xFF, 0x0D},
    /* 7 ATCI：读模块概况（ASCII "ATCI\r" 的二进制形式） */
    {0x41, 0x54, 0x43, 0x49, 0x0D},
};

/* 每帧实际长度：表是定长二维数组，长度必须单独给 */
static const uint8_t s_cfg_len[LORA_CFG_FRAME_NUM] =
{
    10U, 8U, 8U, 8U, 8U, 8U, 8U, 5U
};

/* ==================== 运行状态 ==================== */

/* 全部状态收在一个结构里：LoRa_Init 一次 memset 就回到出厂态 */
static struct
{
    lora_state_t state;                                         /* 配置状态机 */
    uint8_t      cfg_idx;                                       /* 下一条要发的配置帧 */
    uint32_t     cfg_tick;                                      /* 配置帧间隔基准 */
    uint32_t     info_tick;                                     /* ATCI 发出时刻，判 3s 超时 */
    bool         info_got;                                      /* ATCI 是否已应答 */
    char         info[LORA_INFO_MAX];                           /* 清洗后的 ATCI 应答 */

    char         rx[LORA_JSON_MAX + 1U];                        /* 当前帧拼装区 */
    uint16_t     rx_len;                                        /* 已拼字节数 */
    bool         rx_active;                                     /* 本帧是否已收到首字节 */
    bool         rx_overflow;                                   /* 本帧因超长整帧丢弃 */
    uint32_t     rx_last_ms;                                     /* 最后一个字节的时刻（静默判帧用） */

    char         txq[LORA_TXQ_DEPTH][LORA_JSON_MAX + 1U];       /* 业务发送队列 */
    uint8_t      q_head;                                        /* 出队下标 */
    uint8_t      q_tail;                                        /* 入队下标 */
    uint8_t      q_cnt;                                         /* 队列里的条数 */
    uint32_t     tx_tick;                                       /* 两条发送之间的间隔基准 */

    lora_rx_cb_t cb;                                            /* 业务收帧回调 */
    uint32_t     tx_cnt;                                        /* 累计发出业务帧数 */
    uint32_t     rx_cnt;                                        /* 累计收到合法 JSON 帧数 */
    uint32_t     drop_cnt;                                      /* 累计丢弃帧数（超长/非 JSON） */
} s_lora;

/* ==================== 内部函数声明 ==================== */

static uint16_t lora_cfg_frame(uint8_t idx, uint8_t *out);
static void     lora_send_cfg(uint8_t idx);
static void     lora_enter_ready(void);
static void     lora_cfg_poll(void);
static void     lora_rx_byte(uint8_t b);
static void     lora_rx_finish(void);
static void     lora_rx_poll(void);
static void     lora_tx_poll(void);
static uint16_t lora_clean_info(const uint8_t *raw, uint16_t len, char *out, uint16_t cap);
static uint16_t lora_build_motor(char *out, uint16_t cap, const char *value);

#if LORA_LOG_EN
static void     lora_log_hex(const char *tag, const uint8_t *buf, uint16_t len);
#endif

/* ==================== 配置帧组包 ==================== */

/**
  * 函    数：取第 idx 条配置帧（已按 LORA_NETWORK_ID 填好网络 ID）
  * 参    数：idx 0..LORA_CFG_FRAME_NUM-1；out 输出缓冲（至少 LORA_CFG_FRAME_MAX）
  * 返 回 值：帧长，0 = 参数非法
  * 注    意：网络 ID 是 24bit 大端，官方字节顺序 <idH> <idM> <idL>，
  *           低字节在最后。这里用移位拼而不是硬编码，换 ID 只改宏。
  */
static uint16_t lora_cfg_frame(uint8_t idx, uint8_t *out)
{
    uint16_t len;

    if ((out == NULL) || (idx >= LORA_CFG_FRAME_NUM))
    {
        return 0U;
    }

    len = (uint16_t)s_cfg_len[idx];
    memcpy(out, s_cfg_tab[idx], len);

    if (idx == 0U)
    {
        out[6] = (uint8_t)((LORA_NETWORK_ID >> 16) & 0xFFUL);
        out[7] = (uint8_t)((LORA_NETWORK_ID >> 8) & 0xFFUL);
        out[8] = (uint8_t)(LORA_NETWORK_ID & 0xFFUL);
    }

    return len;
}

/**
  * 函    数：发一条配置帧（原始字节，不经队列 —— 配置必须在业务之前）
  * 参    数：idx 帧序号
  * 返 回 值：无
  */
static void lora_send_cfg(uint8_t idx)
{
    uint8_t  buf[LORA_CFG_FRAME_MAX];
    uint16_t len;

    len = lora_cfg_frame(idx, buf);
    if (len == 0U)
    {
        return;
    }

    Uart_Write(LORA_UART_CH, buf, len);

#if LORA_LOG_EN
    lora_log_hex("cfg_tx", buf, len);
#endif
}

/**
  * 函    数：切到 READY（幂等）
  * 参    数：无
  * 返 回 值：无
  */
static void lora_enter_ready(void)
{
    if (s_lora.state == LORA_ST_READY)
    {
        return;
    }

    s_lora.state  = LORA_ST_READY;
    s_lora.cfg_idx = LORA_CFG_FRAME_NUM;    /* 配置阶段彻底结束，防重复推进 */

#if LORA_LOG_EN
    Uart_Printf(UART_Debug, "[LORA] ready, info=%s\r\n",
                (s_lora.info[0] != '\0') ? s_lora.info : "(none)");
#endif
}

/**
  * 函    数：配置状态机推进一步（非阻塞，每圈调一次）
  * 参    数：无
  * 返 回 值：无
  *
  * 流转：IDLE/Init → CONFIG（8 帧，每 LORA_CFG_GAP_MS 一帧）
  *                → INFO（发完 ATCI，等应答最长 3s）
  *                → READY（收到 ATCI 应答，或超时仍强行 READY）
  */
static void lora_cfg_poll(void)
{
    if (s_lora.state == LORA_ST_CONFIG)
    {
        /* 官方用 delay_ms(600) 隔开；这里用定时器，主循环不被占住 */
        if (Timer_Expired(&s_lora.cfg_tick, LORA_CFG_GAP_MS) == 0U)
        {
            return;
        }

        if (s_lora.cfg_idx < LORA_CFG_FRAME_NUM)
        {
            lora_send_cfg(s_lora.cfg_idx);
            s_lora.cfg_idx++;
        }

        if (s_lora.cfg_idx >= LORA_CFG_FRAME_NUM)
        {
            /* 最后一条就是 ATCI：切 INFO 并起 3s 应答窗口 */
            s_lora.state     = LORA_ST_INFO;
            s_lora.info_tick = Board_Millis();
        }
        return;
    }

    if (s_lora.state == LORA_ST_INFO)
    {
        if (s_lora.info_got)
        {
            lora_enter_ready();             /* 正常路径：应答已在收包处解析完 */
            return;
        }

        /* 3s 没应答：模块没插 / 波特率不对 / 固件不支持 AT。
           不重试到死（官方 100×100ms 会把看门狗拖挂），记一行日志后放行业务，
           现场靠 CLI `lora info` 判断问题。 */
        if (Timer_Timeout(&s_lora.info_tick, LORA_INFO_TIMEOUT_MS) != 0U)
        {
            Uart_Printf(UART_Debug, "[LORA] cfg no reply\r\n");
            lora_enter_ready();
        }
    }
}

/* ==================== 收包：静默判帧 + JSON 校验 ==================== */

/**
  * 函    数：把 ATCI 原始应答清洗成一行可打印字符串
  * 参    数：raw 原始字节；len 长度；out 输出；cap 输出容量
  * 返 回 值：写入的字符数（不含 NUL），0 = 无有效内容
  * 注    意：模块应答是二进制+ASCII 混合且带 \r\n，直接 %s 打印会截断/乱码；
  *           这里 \r\n 折叠成一个空格，不可打印字节替换成 '.'，
  *           保证 LoRa_Info() 返回的东西能直接进 CLI 和日志。
  */
static uint16_t lora_clean_info(const uint8_t *raw, uint16_t len, char *out, uint16_t cap)
{
    uint16_t i;
    uint16_t n = 0U;
    uint8_t  b;

    if ((raw == NULL) || (out == NULL) || (cap == 0U))
    {
        return 0U;
    }

    for (i = 0U; (i < len) && ((uint16_t)(n + 1U) < cap); i++)
    {
        b = raw[i];

        if ((b == (uint8_t)'\r') || (b == (uint8_t)'\n'))
        {
            /* 连续 \r\n 只折叠一个空格，末尾空格最后统一去掉 */
            if ((n > 0U) && (out[n - 1U] != ' '))
            {
                out[n++] = ' ';
            }
            continue;
        }

        if ((b >= 0x20U) && (b <= 0x7EU))
        {
            out[n++] = (char)b;
        }
        else
        {
            out[n++] = '.';                 /* 二进制字节占个位，保留位置信息 */
        }
    }

    while ((n > 0U) && (out[n - 1U] == ' '))
    {
        n--;                                /* 去尾部空格，CLI 看着干净 */
    }

    out[n] = '\0';
    return n;
}

/**
  * 函    数：处理一个收到的字节
  * 参    数：b 字节
  * 返 回 值：无
  *
  * 判帧策略（双保险，官方串口例程只认 IDLE，这里不依赖中断是否开 IDLE）：
  *   1. 收到 \r 或 \n 立即结帧（兼容 PC 用串口助手发 JSON + 回车）；
  *   2. 连续 LORA_RX_GAP_MS 无新字节，由 lora_rx_poll 结帧（JSON 不带换行也能收）。
  */
static void lora_rx_byte(uint8_t b)
{
    if ((b == (uint8_t)'\r') || (b == (uint8_t)'\n'))
    {
        if (s_lora.rx_active)
        {
            lora_rx_finish();
        }
        return;
    }

    if (!s_lora.rx_active)
    {
        /* 新一帧的首字节：清掉上一帧的残留 */
        s_lora.rx_active   = true;
        s_lora.rx_len      = 0U;
        s_lora.rx_overflow = false;
    }

    if (s_lora.rx_overflow)
    {
        return;                             /* 整帧已判废，只等结束符/静默来清状态 */
    }

    if (s_lora.rx_len >= LORA_JSON_MAX)
    {
        /* 超长整帧丢弃：半截 JSON 送业务比丢帧更危险（会解析出半个字段） */
        s_lora.rx_overflow = true;
        s_lora.drop_cnt++;
#if LORA_LOG_EN
        Uart_Printf(UART_Debug, "[LORA] rx too long, drop %u\r\n",
                    (unsigned)s_lora.drop_cnt);
#endif
        return;
    }

    s_lora.rx[s_lora.rx_len] = (char)b;
    s_lora.rx_len++;
}

/**
  * 函    数：结帧并按当前状态分发
  * 参    数：无
  * 返 回 值：无
  *
  * 分发规则：
  *   CONFIG —— 只记十六进制日志，二进制回显绝不进业务解析；
  *   INFO   —— 以 'A'(0x41) 开头视为 ATCI 应答，清洗存 Info，随后 READY；
  *   READY  —— 必须 '{' 开头、'}' 结尾才回调 s_rx_cb(json, len)，否则计数丢弃。
  */
static void lora_rx_finish(void)
{
    uint16_t len  = s_lora.rx_len;
    bool     over = s_lora.rx_overflow;

    s_lora.rx[len]     = '\0';              /* 缓冲留了 +1，这里下标最大 LORA_JSON_MAX */
    s_lora.rx_active   = false;
    s_lora.rx_len      = 0U;
    s_lora.rx_overflow = false;

    if (over || (len == 0U))
    {
        return;                             /* 超长已经在收字节时计过数 */
    }

    switch (s_lora.state)
    {
        case LORA_ST_CONFIG:
#if LORA_LOG_EN
            lora_log_hex("cfg_rx", (const uint8_t *)s_lora.rx, len);
#endif
            return;

        case LORA_ST_INFO:
            /* 官方 ATCI 应答前缀是 "ATCI-"（41 54 43 49 2D）；只判首字节 0x41
               会把前面 ATWR 配置帧的回显也当成 ATCI 通过，模块其实没回答。 */
            if ((len >= 5U) &&
                (s_lora.rx[0] == 0x41U) && (s_lora.rx[1] == 0x54U) &&
                (s_lora.rx[2] == 0x43U) && (s_lora.rx[3] == 0x49U) &&
                (s_lora.rx[4] == 0x2DU))
            {
                (void)lora_clean_info((const uint8_t *)s_lora.rx, len,
                                      s_lora.info, (uint16_t)LORA_INFO_MAX);
                s_lora.info_got = true;
#if LORA_LOG_EN
                Uart_Printf(UART_Debug, "[LORA] ATCI: %s\r\n", s_lora.info);
#endif
                lora_enter_ready();
            }
#if LORA_LOG_EN
            else
            {
                /* 迟到的 ATWR 回显：只记日志，继续等真正的 ATCI 应答 */
                lora_log_hex("info_rx", (const uint8_t *)s_lora.rx, len);
            }
#endif
            return;

        case LORA_ST_READY:
            if ((len >= 2U) && (s_lora.rx[0] == '{') && (s_lora.rx[len - 1U] == '}'))
            {
                s_lora.rx_cnt++;
#if LORA_LOG_EN
                Uart_Printf(UART_Debug, "[LORA] RX %s\r\n", s_lora.rx);
#endif
                if (s_lora.cb != NULL)
                {
                    s_lora.cb(s_lora.rx, len);  /* 回调里只允许组包头/置标志 */
                }
            }
            else
            {
                s_lora.drop_cnt++;
#if LORA_LOG_EN
                Uart_Printf(UART_Debug, "[LORA] rx not json, drop %u\r\n",
                            (unsigned)s_lora.drop_cnt);
#endif
            }
            return;

        case LORA_ST_IDLE:
        default:
            return;
    }
}

/**
  * 函    数：从 DMA 环形缓冲搬字节 + 静默判帧
  * 参    数：无
  * 返 回 值：无
  * 注    意：搬字节用 Uart_Available 判空，空读也会把 Uart_FrameReady 的
  *           idle_flag 清掉；本层判帧只靠「静默 30ms」，所以不用它当判据。
  */
static void lora_rx_poll(void)
{
    uint8_t  chunk[LORA_RX_CHUNK];
    uint16_t got;
    uint16_t i;
    uint8_t  loops = 0U;

    while ((loops < LORA_RX_LOOP_MAX) && (Uart_Available(LORA_UART_CH) > 0U))
    {
        got = Uart_Read(LORA_UART_CH, chunk, (uint16_t)sizeof(chunk));
        if (got == 0U)
        {
            break;
        }

        s_lora.rx_last_ms = Board_Millis();
        for (i = 0U; i < got; i++)
        {
            lora_rx_byte(chunk[i]);
        }
        loops++;
    }

    /* 帧间静默 ≥ LORA_RX_GAP_MS 即认为一帧结束（115200 下一包 JSON <10ms） */
    if (s_lora.rx_active &&
        ((uint32_t)(Board_Millis() - s_lora.rx_last_ms) >= LORA_RX_GAP_MS))
    {
        lora_rx_finish();
    }
}

/* ==================== 发送 ==================== */

/**
  * 函    数：业务发送队列出队（按 LORA_TX_GAP_MS 节流）
  * 参    数：无
  * 返 回 值：无
  * 注    意：直发原文，不加 \r\n、不加长度头 —— 官方 Module_send_data_MESH()
  *           就是 USART3TxStr(data) 一把梭，对端按 JSON 大括号识别。
  */
static void lora_tx_poll(void)
{
    const char *p;
    uint16_t    len;

    if ((s_lora.q_cnt == 0U) || (s_lora.state != LORA_ST_READY))
    {
        return;
    }

    if (Timer_Expired(&s_lora.tx_tick, LORA_TX_GAP_MS) == 0U)
    {
        return;
    }

    p   = s_lora.txq[s_lora.q_head];
    len = (uint16_t)strlen(p);

    if (len > 0U)
    {
        Uart_Write(LORA_UART_CH, (const uint8_t *)p, len);
        s_lora.tx_cnt++;
#if LORA_LOG_EN
        Uart_Printf(UART_Debug, "[LORA] TX %s\r\n", p);
#endif
    }

    s_lora.q_head = (uint8_t)((s_lora.q_head + 1U) % LORA_TXQ_DEPTH);
    s_lora.q_cnt--;
}

/**
  * 函    数：组电机命令 JSON：{"cmd":"motor","value":"<value>"}
  * 参    数：out 输出；cap 容量；value 命令值文本（"0"/"-1"/"1"/"2"）
  * 返 回 值：帧长，0 = 失败/容量不够
  * 注    意：value 原样嵌入，不做 JSON 转义 —— 调用方传的是数字串（协议约定），
  *           传带引号/反斜杠的文本会拼出非法 JSON，这一点在头文件注释里已限定。
  */
static uint16_t lora_build_motor(char *out, uint16_t cap, const char *value)
{
    int r;

    if ((out == NULL) || (value == NULL) || (cap == 0U))
    {
        return 0U;
    }

    r = snprintf(out, (size_t)cap, "{\"cmd\":\"motor\",\"value\":\"%s\"}", value);
    if ((r <= 0) || ((uint16_t)r >= cap))
    {
        return 0U;                          /* 截断一律当失败，不发半截 JSON */
    }

    return (uint16_t)r;
}

#if LORA_LOG_EN
/**
  * 函    数：打一行十六进制日志（最多 LORA_LOG_HEX_MAX 字节，超出打 "..."）
  * 参    数：tag 标记；buf 数据；len 长度
  * 返 回 值：无
  * 注 意：Uart_Printf 内部只有 100 字节缓冲，所以这里限长，
  *           配置帧 8~10 字节正好一行打完，便于和官方例程逐字节对照。
  */
static void lora_log_hex(const char *tag, const uint8_t *buf, uint16_t len)
{
    static const char k_hex[] = "0123456789ABCDEF";
    char     line[(3U * LORA_LOG_HEX_MAX) + 1U];
    uint16_t i;
    uint16_t n    = 0U;
    uint16_t show = (len > (uint16_t)LORA_LOG_HEX_MAX) ? (uint16_t)LORA_LOG_HEX_MAX : len;

    for (i = 0U; i < show; i++)
    {
        line[n++] = k_hex[(buf[i] >> 4) & 0x0FU];
        line[n++] = k_hex[buf[i] & 0x0FU];
        line[n++] = ' ';
    }
    line[n] = '\0';

    Uart_Printf(UART_Debug, "[LORA] %s %s%s\r\n",
                tag, line, (len > show) ? "..." : "");
}
#endif /* LORA_LOG_EN */

/* ==================== 对外接口 ==================== */

/**
  * 函    数：初始化（只清状态；Uart_Init 之后调用）
  * 参    数：无
  * 返 回 值：无
  * 注    意：不在这里发配置帧 —— 上电时序由 LoRa_Task 一圈一圈推进，
  *           main.c 的 USER CODE BEGIN 2 里调用不会多停 1.6s。
  */
void LoRa_Init(void)
{
    memset(&s_lora, 0, sizeof(s_lora));

    s_lora.state    = LORA_ST_CONFIG;       /* Task 第一次调用就开始发第 0 帧 */
    s_lora.cfg_tick = Board_Millis() - LORA_CFG_GAP_MS;  /* 回拨一个间隔，立即到期 */
    s_lora.tx_tick  = Board_Millis() - LORA_TX_GAP_MS;   /* 首条业务帧不被白等 100ms */
    s_lora.rx_last_ms = Board_Millis();

    Uart_FlushRx(LORA_UART_CH);             /* 丢掉上电前的残渣 */

#if LORA_LOG_EN
    Uart_Printf(UART_Debug, "[LORA] init net=%06lX\r\n",
                (unsigned long)LORA_NETWORK_ID);
#endif
}

/**
  * 函    数：周期任务：推进配置状态机、收 JSON 帧、超时恢复
  * 参    数：无
  * 返 回 值：无
  */
void LoRa_Task(void)
{
    lora_cfg_poll();        /* 先推进配置，让 READY 尽量早生效 */
    lora_rx_poll();         /* 收字节 + 静默判帧 + 按状态分发 */
    lora_tx_poll();         /* 业务队列出队 */
}

/**
  * 函    数：是否已配置完成、可收发
  * 参    数：无
  * 返 回 值：true = READY
  */
bool LoRa_Ready(void)
{
    return (s_lora.state == LORA_ST_READY);
}

/**
  * 函    数：发一帧 JSON（非阻塞入队）
  * 参    数：json 以 NUL 结尾的 JSON 原文
  * 返 回 值：true = 已入队；false = 未 READY / 空串 / 超长 / 队列满
  * 注    意：官方透传不补 \r\n，这里也不补。
  */
bool LoRa_SendJson(const char *json)
{
    size_t len;

    if (json == NULL)
    {
        return false;
    }

    if (s_lora.state != LORA_ST_READY)
    {
        return false;
    }

    len = strlen(json);
    if ((len == 0U) || (len > (size_t)LORA_JSON_MAX))
    {
        return false;
    }

    if (s_lora.q_cnt >= LORA_TXQ_DEPTH)
    {
        return false;                       /* 深度 2，满了就让调用方下一圈重试 */
    }

    memcpy(s_lora.txq[s_lora.q_tail], json, len + 1U);
    s_lora.q_tail = (uint8_t)((s_lora.q_tail + 1U) % LORA_TXQ_DEPTH);
    s_lora.q_cnt++;

    return true;
}

/**
  * 函    数：发一条电机命令 {"cmd":"motor","value":"<value>"}
  * 参    数：value 命令值文本
  * 返 回 值：true = 已入队
  */
bool LoRa_SendMotorCommand(const char *value)
{
    char     buf[LORA_JSON_MAX + 1U];
    uint16_t n;

    if (value == NULL)
    {
        return false;
    }

    n = lora_build_motor(buf, (uint16_t)sizeof(buf), value);
    if (n == 0U)
    {
        return false;
    }

    return LoRa_SendJson(buf);
}

/**
  * 函    数：设置收帧回调
  * 参    数：cb 回调，NULL = 注销
  * 返 回 值：无
  */
void LoRa_SetRxHandler(lora_rx_cb_t cb)
{
    s_lora.cb = cb;
}

/**
  * 函    数：当前状态短字符串（CLI 显示）
  * 参    数：无
  * 返 回 值：静态字符串，不释放
  */
const char *LoRa_StateStr(void)
{
    switch (s_lora.state)
    {
        case LORA_ST_CONFIG: return "CONFIG";
        case LORA_ST_INFO:   return "INFO";
        case LORA_ST_READY:  return "READY";
        case LORA_ST_IDLE:
        default:             return "IDLE";
    }
}

/**
  * 函    数：最近一次 ATCI 读回的信息（配置失败时看它）
  * 参    数：无
  * 返 回 值：静态字符串；没读到过就是空串
  */
const char *LoRa_Info(void)
{
    return s_lora.info;
}

/**
  * 函    数：自检：配置帧字节、ATCI 应答提取、电机 JSON 组包（不碰串口）
  * 参    数：无
  * 返 回 值：0 = 全过；1..8 = 第几条配置帧不一致；9 = ATCI 清洗失败；
  *           10 = 电机 JSON 组包失败
  * 注    意：自检里另写一份期望字节，不和 s_cfg_tab 共用 —— 拿表跟自己比
  *           等于没测。网络 ID 三字节按宏展开，改 ID 后自检自动跟着变。
  */
int LoRa_SelfTest(void)
{
    /* 期望值：独立于 s_cfg_tab 抄写，逐字节比对才有意义 */
    static const uint8_t exp[LORA_CFG_FRAME_NUM][LORA_CFG_FRAME_MAX] =
    {
        {0x41, 0x54, 0x57, 0x52, 0x05, 0x12,
         (uint8_t)((LORA_NETWORK_ID >> 16) & 0xFFUL),
         (uint8_t)((LORA_NETWORK_ID >> 8) & 0xFFUL),
         (uint8_t)(LORA_NETWORK_ID & 0xFFUL), 0x0D},
        {0x41, 0x54, 0x57, 0x52, 0x03, 0x2E, 0x00, 0x0D},
        {0x41, 0x54, 0x57, 0x52, 0x03, 0x04, 0x07, 0x0D},
        {0x41, 0x54, 0x57, 0x52, 0x03, 0x3E, 0x00, 0x0D},
        {0x41, 0x54, 0x57, 0x52, 0x03, 0x00, LORA_PWR_BYTE, 0x0D},
        {0x41, 0x54, 0x57, 0x52, 0x03, 0x00, LORA_PWR_BYTE, 0x0D},
        {0x41, 0x54, 0x57, 0x52, 0x03, 0x1D, 0xFF, 0x0D},
        {0x41, 0x54, 0x43, 0x49, 0x0D},
    };

    uint8_t  buf[LORA_CFG_FRAME_MAX];
    char     info[LORA_INFO_MAX];
    char     json[LORA_JSON_MAX + 1U];
    uint16_t n;
    uint16_t i;
    int      r;

    /* item 1..8：8 条配置帧逐字节比对（含网络 ID 三字节展开） */
    for (i = 0U; i < LORA_CFG_FRAME_NUM; i++)
    {
        memset(buf, 0, sizeof(buf));
        n = lora_cfg_frame((uint8_t)i, buf);

        if (n != (uint16_t)s_cfg_len[i])
        {
            return (int)i + 1;
        }
        if (memcmp(buf, exp[i], n) != 0)
        {
            return (int)i + 1;
        }
    }

    /* item 9：ATCI 应答提取 —— 喂一帧带 \r\n 和二进制字节的假应答 */
    {
        static const uint8_t raw[] =
        {
            'A', 'T', 'C', 'I', '-', 0x02, 0x00, 0x07, 'X', '\r', '\n'
        };

        n = lora_clean_info(raw, (uint16_t)sizeof(raw), info, (uint16_t)sizeof(info));
        if (n == 0U)
        {
            return 9;
        }
        if (strncmp(info, "ATCI-", 5U) != 0)
        {
            return 9;
        }
        for (i = 0U; i < n; i++)
        {
            if ((info[i] < 0x20) || (info[i] > 0x7E))
            {
                return 9;                   /* 清洗后必须全可打印 */
            }
        }
    }

    /* item 10：电机命令组包 */
    n = lora_build_motor(json, (uint16_t)sizeof(json), "-1");
    if (n == 0U)
    {
        return 10;
    }
    r = strcmp(json, "{\"cmd\":\"motor\",\"value\":\"-1\"}");
    if (r != 0)
    {
        return 10;
    }

    return 0;
}

#else   /* LORA_ENABLE == 0：整段编成空函数，调用方不用加条件编译 */

void LoRa_Init(void)
{
}

void LoRa_Task(void)
{
}

bool LoRa_Ready(void)
{
    return false;
}

bool LoRa_SendJson(const char *json)
{
    (void)json;
    return false;
}

bool LoRa_SendMotorCommand(const char *value)
{
    (void)value;
    return false;
}

void LoRa_SetRxHandler(lora_rx_cb_t cb)
{
    (void)cb;
}

const char *LoRa_StateStr(void)
{
    return "OFF";
}

const char *LoRa_Info(void)
{
    return "";
}

int LoRa_SelfTest(void)
{
    return -1;                              /* 未启用，自检无意义 */
}

#endif /* LORA_ENABLE */

/**
  * ==================== 与官方实现对照 ====================
  *
  * 一、逐字节照抄官方的部分（方案 §7.8 / 网关版 lora.c:19-28）
  *   Set_NetWork_cmd          {41 54 57 52 05 12 00 00 00 0D}
  *   Set_Frequency_cmd        {41 54 57 52 03 2E 00 0D}
  *   Set_Channel_cmd          {41 54 57 52 03 04 07 0D}
  *   Set_Rate_cmd             {41 54 57 52 03 3E 00 0D}
  *   Set_Power_cmd            {41 54 57 52 03 00 1B 0D}
  *   Set_Function_Status_cmd  {41 54 57 52 03 00 1B 0D}
  *   Set_Loop_Times_cmd       {41 54 57 52 03 1D FF 0D}
  *   Info_cmd                 {41 54 43 49 0D}
  *   发送顺序也与官方 Init_LORA255() + Read_LORA255() 一致；
  *   网络 ID 后 3 字节按官方「大端、低字节在最后」展开。
  *
  * 二、按本工程串口层改掉的部分
  *   1. 官方 send_command_and_receive_response()：while(100) { 清缓冲;
  *      发; delay_ms(100); memcmp(回显, 命令) } —— 同步阻塞、最长 10s。
  *      本实现：状态机 + Timer_Expired，每 LORA_CFG_GAP_MS 推一帧，零 delay；
  *      回显只打日志（cfg_rx），不做 memcmp 判定（ATWR 回显格式各固件不一，
  *      且现场真正的判据是 ATCI 的 ASCII 应答）。
  *   2. 官方 USART3TxData_hex()/USART3TxStr() 直接写 USART3 DR。
  *      本实现走 Uart_Write(UART_LORA, ...)（HAL_UART_Transmit + 超时），
  *      与工程其余模块同一套底层，DMA/中断细节留在 BSP 层。
  *   3. 官方 LORA255_USART_RX_BUF 是「整块缓冲 + 手动 CLR」，靠 delay 保证
  *      一帧收全；本实现用 Uart_Available/Uart_Read 取字节流，
  *      以「帧间静默 LORA_RX_GAP_MS」+「\r\n 结尾」双判据结帧，
  *      不依赖发送方带换行，也不依赖 IDLE 中断的时序。
  *   4. 官方 Module_send_data_MESH() 是 USART3TxStr(data) 原文直发。
  *      本实现一致：不加 \r\n、不加长度头、不转义；只多了一层深度 2 的
  *      非阻塞队列 + LORA_TX_GAP_MS 节流（避免业务层连发把模块灌爆）。
  *   5. 官方把「配置」写在 main 的初始化里一次性跑完；本实现拆成
  *      LoRa_Init（只清状态）+ LoRa_Task（推进状态机），配置期间
  *      LoRa_SendJson 一律返回 false，业务层自己决定丢还是等。
  *
  * 三、官方没做、本工程补上的
  *   1. 超长帧整帧丢弃并计数（官方 RX_BUF 是定长数组，溢出会被覆盖，
  *      不会告诉上层）；半截 JSON 比丢帧更危险，这里宁可丢。
  *   2. ATCI 应答清洗：官方直接 sprintf 二进制到字符串，日志里是乱码；
  *      这里 \r\n 折空格、不可打印字节替 '.'，最多 64 字节。
  *   3. 配置超时兜底：3s 无应答仍进 READY + 一行 [LORA] cfg no reply，
  *      避免官方那种「模块没插就永远卡在初始化」。
  *   4. LoRa_SelfTest()：官方没有任何自检；这里把 8 条帧、ATCI 清洗、
  *      电机 JSON 组包做成纯内存校验，上板前就能抓字节错误。
  */
