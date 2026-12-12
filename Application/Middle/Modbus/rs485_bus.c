/**
  * RS485 总线独占仲裁（UART5 9600 8N1）
  *
  * 为什么需要这一层：
  *   官方工程里 RS485 只挂 Modbus 从站；我们要在同一条 485 总线上再挂步进电机
  *   （0xFA 私有协议）和继电器，两种协议不能同时收发，也不能交错字节。
  *   所以把 UART5 的「谁在说话」「一句话说完没有」收进这一层：
  *     - Acquire/Release 做独占；拿不到就下一轮再来（绝不阻塞主循环）；
  *     - Send 记下发送时刻，TakeResponse 用「总线静默时长」判一帧结束（T3.5）；
  *     - 顺手丢弃 USB-485 转换器的本地回显，避免把请求当成应答。
  *
  * 帧结束判定用静默时间而不是固定长度：Modbus 应答长度随读的寄存器数变化，
  * 电机 0xFB 应答长度也随命令变化，只有 T3.5（9600 下 1 字节约 1.04ms，
  * 3.5 字符 ≈3.6ms，这里按 20ms 留足余量）能通用。
  */
#include "rs485_bus.h"
#include "uart_app.h"
#include "board.h"

#include <string.h>

#if RS485_RX_MAX < 8
#error "RS485_RX_MAX 太小"
#endif

static rs485_owner_t s_owner = RS485_OWNER_NONE;

static uint8_t  s_rx[RS485_RX_MAX];
static uint16_t s_rx_len;
static uint32_t s_last_rx_ms;      /* 最后一个字节到达时刻，用于判帧结束 */
static uint32_t s_tx_ms;           /* 最近一次 Send 完成时刻，用于超时 */
static bool     s_sent;

/* 回显丢弃：USB-485 转换器会把本机发出去的内容回读一遍。
 * 用「逐字节与发送内容比对」的方式识别，比对成功才丢，避免误丢真实应答。 */
static uint8_t  s_echo_pat[RS485_RX_MAX];
static uint16_t s_echo_len;
static uint16_t s_echo_pos;

static uint32_t s_drop_echo;
static uint32_t s_overflow;
static uint32_t s_stray;           /* 空闲期丢弃的残留野帧个数 */

void Rs485Bus_Init(void)
{
    s_owner = RS485_OWNER_NONE;
    s_rx_len = 0;
    s_last_rx_ms = 0;
    s_tx_ms = 0;
    s_sent = false;
    s_echo_len = 0;
    s_echo_pos = 0;
    s_drop_echo = 0;
    s_overflow = 0;
    Uart_FlushRx(UART_RS485);
}

/**
  * 逐字节把 UART5 环形缓冲搬进本地帧缓冲，同时处理回显与溢出。
  */
void Rs485Bus_Poll(void)
{
    uint8_t b;
    uint32_t now = Board_Millis();

    while (Uart_Available(UART_RS485) > 0)
    {
        if (Uart_Read(UART_RS485, &b, 1) != 1)
        {
            break;
        }

        /* 正在等自己的回显：字节对得上就丢，一旦对不上说明回显结束，
           把当前字节当作真实数据继续处理。 */
        if (s_echo_len > 0)
        {
            if (b == s_echo_pat[s_echo_pos])
            {
                s_echo_pos++;
                s_drop_echo++;
                if (s_echo_pos >= s_echo_len)
                {
                    s_echo_len = 0;
                    s_echo_pos = 0;
                }
                continue;
            }
            s_echo_len = 0;
            s_echo_pos = 0;
        }

        if (s_rx_len < RS485_RX_MAX)
        {
            s_rx[s_rx_len++] = b;
        }
        else
        {
            s_overflow++;
        }
        s_last_rx_ms = now;
    }

    /* 空闲期残留帧必须排空：电机固件在运动结束时会补发 0x01/0x02 状态帧，
       落在没人取应答的空闲窗口里就会永久占着缓冲，让 Acquire() 之后再无成功
       （表现为按键/云端/CLI 的电机命令全部静默失效，直到重启）。 */
    if ((s_owner == RS485_OWNER_NONE) && (s_rx_len > 0U) &&
        ((uint32_t)(now - s_last_rx_ms) >= RS485_T35_MS))
    {
        s_rx_len = 0U;
        s_echo_len = 0U;
        s_echo_pos = 0U;
        s_stray++;
    }
}

bool Rs485Bus_Acquire(rs485_owner_t owner)
{
    uint32_t now;

    if (owner == RS485_OWNER_NONE || owner >= RS485_OWNER_MAX)
    {
        return false;
    }
    if (s_owner == owner)
    {
        return true;                       /* 幂等，重复申请成功 */
    }
    if (s_owner != RS485_OWNER_NONE)
    {
        return false;                      /* 别人正在用 */
    }

    /* 总线空闲才允许上锁：手上有未取走的应答，或上一帧刚结束不足 T3.5。 */
    now = Board_Millis();
    if (s_rx_len > 0 || Uart_Available(UART_RS485) > 0)
    {
        return false;
    }
    if (s_sent && (now - s_last_rx_ms) < RS485_T35_MS && (now - s_tx_ms) < RS485_T35_MS)
    {
        /* 上一次交互刚结束，等总线静默够 T3.5 再说话（从站需要帧间间隔）。 */
        return false;
    }

    s_owner = owner;
    s_rx_len = 0;
    s_echo_len = 0;
    s_echo_pos = 0;
    s_sent = false;
    return true;
}

void Rs485Bus_Release(rs485_owner_t owner)
{
    if (s_owner == owner)
    {
        s_owner = RS485_OWNER_NONE;
    }
}

bool Rs485Bus_IsFree(void)
{
    return (s_owner == RS485_OWNER_NONE);
}

rs485_owner_t Rs485Bus_Owner(void)
{
    return s_owner;
}

/**
  * 发送一帧（调用方必须已 Acquire）。
  * timeout_ms 目前只用于记录，真正的超时在 TakeResponse 里判；
  * 保留参数是为了将来换成分块发送时不用改接口。
  */
bool Rs485Bus_Send(const uint8_t *tx, uint16_t len, uint16_t timeout_ms)
{
    (void)timeout_ms;

    if (tx == NULL || len == 0 || len > RS485_RX_MAX)
    {
        return false;
    }
    if (s_owner == RS485_OWNER_NONE)
    {
        return false;                      /* 没上锁不许发，防止抢总线 */
    }

    s_rx_len = 0;
    s_last_rx_ms = Board_Millis();
    s_tx_ms = s_last_rx_ms;
    s_sent = true;

#if RS485_DISCARD_ECHO
    memcpy(s_echo_pat, tx, len);
    s_echo_len = len;
    s_echo_pos = 0;
#else
    s_echo_len = 0;
    s_echo_pos = 0;
#endif

    Uart_FlushRx(UART_RS485);
    Uart_Write(UART_RS485, tx, len);
    return true;
}

/**
  * 取一帧应答。
  * 返回 >0：整帧长度（已从内部缓冲取走）；
  * 返回 0 ：还没收到完整帧，调用方下一轮再试；
  * 返回 RS485_RX_TIMEOUT：静默超时，肯定没有应答了；
  * 返回 RS485_RX_BUSY：当前不是本使用者的时段 / 参数错误。
  */
int16_t Rs485Bus_TakeResponse(uint8_t *buf, uint16_t cap)
{
    uint32_t now;

    if (buf == NULL || cap == 0)
    {
        return RS485_RX_BUSY;
    }
    if (s_owner == RS485_OWNER_NONE)
    {
        return RS485_RX_BUSY;
    }

    Rs485Bus_Poll();

    now = Board_Millis();

    if (s_rx_len > 0 && (now - s_last_rx_ms) >= RS485_T35_MS)
    {
        uint16_t n = s_rx_len;
        if (n > cap)
        {
            n = cap;
        }
        memcpy(buf, s_rx, n);
        s_rx_len = 0;
        s_echo_len = 0;
        s_echo_pos = 0;
        return (int16_t)n;
    }

    if (s_rx_len == 0 && s_sent && (now - s_tx_ms) >= RS485_TIMEOUT_MS)
    {
        s_sent = false;
        return RS485_RX_TIMEOUT;
    }

    return RS485_RX_WAIT;
}

bool Rs485Bus_Waiting(void)
{
    return (s_owner != RS485_OWNER_NONE);
}

uint32_t Rs485Bus_DroppedEcho(void)
{
    return s_drop_echo;
}

uint32_t Rs485Bus_Overflow(void)
{
    return s_overflow;
}