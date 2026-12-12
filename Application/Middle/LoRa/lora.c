/**
  * LoRa 上报层实现：组帧 → 发送 → 收行 → 解析。
  *
  * 设计原则就三条：
  *   1) 非阻塞。周期用 Timer_Expired 判，不许 HAL_Delay。
  *   2) 不假设一次读只给一行。DMA 是字节流，可能粘包也可能半包，
  *      所以按 '\n' 逐字节断帧，'\r' 直接跳过（PC 发 \r\n 或 \n 都行）。
  *   3) 帧照发，数据是否有效由 flags 说明（v1 起）。
  *      以前是 ok_cnt == 0 就静默，结果没接传感器时对面一帧都收不到、
  *      分不清"没采到"和"设备没上电"。现在照发 0.00，flags bit0 = 0 表示无效。
  */
#include "lora.h"
#include "Adc_Knob.h"
#include "board.h"
#include "flash_param.h"   /* 帧里的设备号取自掉电参数 */
#include "rc522.h"         /* flags bit2：当前有没有卡在场（只读缓存） */
#include <stdio.h>
#include <string.h>

#if LORA_ENABLE

/* 全部运行状态收在一个结构里，方便 LoRa_Init 一次清零 */
static struct
{
    uint8_t  seq;              /* 帧序号，0~255 循环 */
    uint32_t report_tick;      /* 上报周期基准 */
    uint32_t last_tx;          /* 上次发送时刻，用于保证最小间隔 */
    uint32_t tx_cnt;           /* 发送帧数 */
    uint32_t rx_cnt;           /* 收到的完整行数 */
    uint32_t drop_cnt;         /* 超长被丢弃的行数 */
    char     line[LORA_RX_LINE_MAX];
    uint16_t line_len;
} s_lora;

/**
  * 函    数：把一个「放大 10 倍」的整数写成带一位小数的文本
  * 参    数：dst 输出位置；cap 剩余容量；v10 数值 ×10（例 252 = 25.2）
  * 返 回 值：写入的字符数，0 = 容量不够
  *
  * 为什么要有它：newlib-nano 的 printf 打 %f 会把整套软浮点拖进来，
  * FLASH 多几 KB；而 9600 波特率下也没有速度余量。
  * 整数拆位拼串又快又小，且不会打出 "25.200000" 这种多余位数。
  */
static uint16_t lora_put_fixed2(char *dst, uint16_t cap, int32_t v100)
{
    char     tmp[12];
    uint8_t  digits = 0U;
    uint16_t n = 0U;
    int32_t  a = (v100 < 0) ? -v100 : v100;
    int      j;

    /* 逐位取余，tmp 里是倒序：tmp[0] 是百分位，tmp[1] 是十位小数，tmp[2..] 是整数位 */
    do
    {
        tmp[digits++] = (char)('0' + (a % 10));
        a /= 10;
    } while ((a > 0) && (digits < (uint8_t)sizeof(tmp)));

    /* 最坏长度 = 符号 + 整数位 + 小数点 + 两位小数，宁宽不窄 */
    if ((uint16_t)(digits + 3U + ((v100 < 0) ? 1U : 0U)) > cap)
    {
        return 0U;
    }

    if (v100 < 0)
    {
        dst[n++] = '-';
    }

    if (digits == 1U)                 /* 5 → "0.05" */
    {
        dst[n++] = '0';
        dst[n++] = '.';
        dst[n++] = '0';
        dst[n++] = tmp[0];
    }
    else if (digits == 2U)            /* 42 → "0.42" */
    {
        dst[n++] = '0';
        dst[n++] = '.';
        dst[n++] = tmp[1];
        dst[n++] = tmp[0];
    }
    else                              /* 2538 → "25.38" */
    {
        for (j = (int)digits - 1; j >= 2; j--)
        {
            dst[n++] = tmp[j];
        }
        dst[n++] = '.';
        dst[n++] = tmp[1];
        dst[n++] = tmp[0];
    }
    return n;
}

/**
  * 函    数：组一帧 $D 数据帧
  * 参    数：out 输出缓冲；cap 容量；seq 序号；mb 采集数据；mv 旋钮毫伏
  * 返 回 值：帧长，0 = 失败
  */
static uint16_t lora_build_data(char *out, uint16_t cap, uint8_t seq,
                                const mb_data_t *mb, uint16_t mv)
{
    /* 四舍五入到两位小数。负温度单独处理，先减 0.5 再取整，
       否则 -5.346 会变成 -5.34（截断）而不是 -5.35。 */
    int32_t  t100 = (int32_t)((mb->temp >= 0.0f) ? (mb->temp * 100.0f + 0.5f)
                                                : (mb->temp * 100.0f - 0.5f));
    int32_t  h100 = (int32_t)(mb->humi * 100.0f + 0.5f);
    const fp_params_t *p = FlashParam_Get();
    uint8_t  flags = 0U;
    uint16_t n;
    uint16_t w;
    int      r;

    /* flags 位定义（见协议文档 §2）：bit0 温湿有效 / bit1 光照有效 /
       bit2 有卡在场 / bit3 存在未清除的采集错误 */
    if (mb->ok_cnt > 0U)  { flags |= 0x01U; }
    if (mb->lux > 0U)     { flags |= 0x02U; }
    if (RC522_GetLastCard(0, 0) != 0U) { flags |= 0x04U; }
    if (mb->err_cnt > 0U) { flags |= 0x08U; }

    /* $D,1,<id>,<seq>,  —— ver 固定 1，接收端按逗号数区分新旧格式 */
    r = snprintf(out, cap, "$D,1,%u,%u,", (unsigned)p->device_id, (unsigned)seq);
    if ((r <= 0) || ((uint16_t)r >= cap))
    {
        return 0U;
    }
    n = (uint16_t)r;

    w = lora_put_fixed2(out + n, (uint16_t)(cap - n), t100);
    if (w == 0U) { return 0U; }
    n = (uint16_t)(n + w);

    out[n++] = ',';

    w = lora_put_fixed2(out + n, (uint16_t)(cap - n), h100);
    if (w == 0U) { return 0U; }
    n = (uint16_t)(n + w);

    r = snprintf(out + n, (size_t)(cap - n), ",%lu,%u,%u\r\n",
                 (unsigned long)mb->lux, (unsigned)mv, (unsigned)flags);
    if ((r <= 0) || ((uint16_t)r >= (uint16_t)(cap - n)))
    {
        return 0U;
    }
    n = (uint16_t)(n + (uint16_t)r);

    return n;
}

/**
  * 函    数：原样发一行（自动补 \r\n）
  * 参    数：s 要发的字符串
  * 返 回 值：1 = 已发出，0 = 参数非法
  */
uint8_t LoRa_SendLine(const char *s)
{
    char     buf[LORA_TX_LINE_MAX];
    uint16_t len;

    if (s == NULL)
    {
        return 0U;
    }

    len = (uint16_t)strlen(s);
    if (len > (uint16_t)(sizeof(buf) - 3U))
    {
        len = (uint16_t)(sizeof(buf) - 3U);      /* 截断而不是溢出 */
    }
    memcpy(buf, s, len);
    buf[len++] = '\r';
    buf[len++] = '\n';

    Uart_Write(LORA_UART_CH, (const uint8_t *)buf, len);
    s_lora.last_tx = Board_Millis();
    s_lora.tx_cnt++;

#if LORA_LOG_EN
    printf("[LORA] TX %s", buf);
#endif

    return 1U;
}

/**
  * 函    数：把一包传感器数据组帧并发出
  * 参    数：mb Modbus 采集结果；mv 旋钮电压毫伏
  * 返 回 值：1 = 已发出，0 = 没数据或参数非法
  */
uint8_t LoRa_ReportSensor(const mb_data_t *mb, uint16_t mv)
{
    char     buf[LORA_TX_LINE_MAX];
    uint16_t n;

    /* 没接传感器也照发：flags 的 bit0 = 0 已经说明"数据无效"，
       对面不会把 0.00 当成真读数。只在指针非法时不发。 */
    if (mb == NULL)
    {
        return 0U;
    }

    n = lora_build_data(buf, (uint16_t)sizeof(buf), s_lora.seq, mb, mv);
    if (n == 0U)
    {
        return 0U;
    }

    s_lora.seq++;               /* 序号只在真正发出后递增 */
    Uart_Write(LORA_UART_CH, (const uint8_t *)buf, n);
    s_lora.last_tx = Board_Millis();
    s_lora.tx_cnt++;

#if LORA_LOG_EN
    printf("[LORA] TX %s", buf);     /* buf 自带 \r\n */
#endif

    return 1U;
}

/**
  * 函    数：处理一条完整的下行行
  * 参    数：line 以 '\0' 结尾的一行（不含 \r\n）
  * 返 回 值：无
  */
static void lora_handle_line(char *line)
{
    s_lora.rx_cnt++;

#if LORA_LOG_EN
    printf("[LORA] RX %s\r\n", line);
#endif

    if (strcmp(line, "$PING") == 0)
    {
        char ack[16];

        (void)snprintf(ack, sizeof(ack), "$P,%u", (unsigned)s_lora.seq);
        (void)LoRa_SendLine(ack);
    }
}

/**
  * 函    数：把串口里的字节攒成行
  * 参    数：无
  * 返 回 值：无
  * 注    意：一次 Uart_Read 最多搬 16 字节，主循环每圈调一次，
  *           9600 下每秒最多 960 字节，来得及。
  */
static void lora_rx_poll(void)
{
    uint8_t  chunk[16];
    uint16_t got;
    uint16_t i;
    uint8_t  b;

    got = Uart_Read(LORA_UART_CH, chunk, (uint16_t)sizeof(chunk));

    for (i = 0U; i < got; i++)
    {
        b = chunk[i];

        if (b == (uint8_t)'\r')
        {
            continue;                       /* \r 忽略，只认 \n 断帧 */
        }

        if (b == (uint8_t)'\n')
        {
            s_lora.line[s_lora.line_len] = '\0';
            if (s_lora.line_len > 0U)
            {
                lora_handle_line(s_lora.line);
            }
            s_lora.line_len = 0U;
            continue;
        }

        if (s_lora.line_len < (LORA_RX_LINE_MAX - 1U))
        {
            s_lora.line[s_lora.line_len++] = (char)b;
        }
        else
        {
            /* 超长：整行丢弃，不能留半截 —— 半截帧被当成命令更危险 */
            s_lora.line_len = 0U;
            s_lora.drop_cnt++;
        }
    }
}

/**
  * 函    数：LoRa 主循环轮询
  * 参    数：无
  * 返 回 值：无
  */
void LoRa_Task(void)
{
    lora_rx_poll();

    /* 先判最小间隔再判周期：间隔没到就先不动周期计数器，
       否则这一轮被吞掉，下一帧要再等满 2s。 */
    if ((Board_Millis() - s_lora.last_tx) < LORA_TX_GAP_MS)
    {
        return;
    }

    if (!Timer_Expired(&s_lora.report_tick, LORA_REPORT_MS))
    {
        return;
    }

    (void)LoRa_ReportSensor(Modbus_Data(), Adc_Knob_MilliVolt(0U));
}

/**
  * 函    数：LoRa 层初始化
  * 参    数：无
  * 返 回 值：无
  */
void LoRa_Init(void)
{
    memset(&s_lora, 0, sizeof(s_lora));

    Uart_FlushRx(LORA_UART_CH);            /* 丢掉上电前的残渣 */

    s_lora.report_tick = Board_Millis();   /* 第一帧在 2s 后发 */
    /* 把「上次发送」推到间隔之外，避免刚上电时被间隔判断挡住第一帧 */
    s_lora.last_tx = Board_Millis() - LORA_TX_GAP_MS;
}

/**
  * 函    数：取累计发送帧数
  * 参    数：无
  * 返 回 值：发送帧数
  */
uint32_t LoRa_TxCount(void)
{
    return s_lora.tx_cnt;
}

/**
  * 函    数：取累计收到的行数
  * 参    数：无
  * 返 回 值：收到的完整行数
  */
uint32_t LoRa_RxCount(void)
{
    return s_lora.rx_cnt;
}

#else   /* LORA_ENABLE == 0：整段编掉，调用方不用加条件编译 */

void    LoRa_Init(void)                    { }
void    LoRa_Task(void)                    { }
uint8_t LoRa_SendLine(const char *s)       { (void)s; return 0U; }
uint8_t LoRa_ReportSensor(const mb_data_t *mb, uint16_t mv)
                                           { (void)mb; (void)mv; return 0U; }
uint32_t LoRa_TxCount(void)                { return 0U; }
uint32_t LoRa_RxCount(void)                { return 0U; }

#endif
