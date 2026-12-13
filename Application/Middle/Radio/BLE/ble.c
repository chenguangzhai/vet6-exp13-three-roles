/**
  * @file    ble.c
  * @brief   VET6 板载蓝牙模块驱动（透传 + 简易 AT）
  *
  * 参考官方例程 `08_实验8-蓝牙模块驱动与数据收发`：PB0=1 选通、PE8 拉高 500ms 复位、
  * 起来后连发 3 秒静默再灌 40 字节唤醒串（模块默认关串口接收，<30 字节不醒），
  * 之后就是双向透传；进 AT 用 `+++`，出 AT 用 `AT+EXIT`。
  * 例程全是 delay 阻塞写法，这里改成按 Timer_Timeout 推进的状态机。
  */
#include "ble.h"

#include <string.h>

#include "uart_app.h"
#include "board.h"

/* ==================== 参数 ==================== */

#define BLE_UART_CH        UART_WIFI      /* 与 WiFi 共用 USART2 */
#define BLE_WAKE_STR       "1234567890123456789012345678901234567890\r\n"

#define BLE_BOOT_MS        3000U          /* 复位释放到模块起来（例程等 3 秒） */
#define BLE_WAKE_WAIT_MS   1000U          /* 唤醒串发出后等它切回正常串口 */
#define BLE_TXQ_DEPTH      4U             /* 发送队列深度 */
#define BLE_TXQ_SIZE       256U           /* 单帧上限 */
#define BLE_RX_CHUNK       64U            /* 每次最多搬运字节数 */
#define BLE_AT_SETTLE_MS   500U           /* `+++` 之后等进 AT */
#define BLE_AT_REPLY_MS    400U           /* 等 AT 命令回应 */
#define BLE_AT_EXIT_MS     300U           /* `AT+EXIT` 之后等回透传 */
#define BLE_AT_CMD_MAX     48U
#define BLE_REPLY_MAX      80U

/* ==================== 状态 ==================== */

typedef enum
{
  BLE_ST_IDLE = 0,
  BLE_ST_BOOT,        /* 等模块起来 */
  BLE_ST_WAKE_WAIT,   /* 唤醒串已发，等它转就绪 */
  BLE_ST_READY        /* 透传可收发 */
} ble_state_t;

typedef enum
{
  BLE_AT_IDLE = 0,
  BLE_AT_ENTER,       /* 已发 `+++`，等进入 AT */
  BLE_AT_WAIT,        /* 命令已发，等 OK/超时 */
  BLE_AT_EXIT         /* 已发 AT+EXIT，等回透传 */
} ble_at_t;

static ble_state_t s_state;
static uint32_t    s_t_state;
static uint32_t    s_t_at;

static ble_at_t s_at;
static char     s_at_cmd[BLE_AT_CMD_MAX];
static char     s_at_reply[BLE_REPLY_MAX];
static uint8_t  s_at_reply_len;

static char s_info[48];
static void (*s_rx_cb)(const uint8_t *data, uint16_t len);

static uint8_t  s_q[BLE_TXQ_DEPTH][BLE_TXQ_SIZE];
static uint16_t s_q_len[BLE_TXQ_DEPTH];
static uint8_t  s_q_head;
static uint8_t  s_q_tail;
static uint8_t  s_q_cnt;

/* ==================== 小工具 ==================== */

/**
  * 函    数：发送队列入队（满则失败，由调用者决定丢帧）
  */
static bool ble_tx_enqueue(const uint8_t *buf, uint16_t len)
{
  uint8_t slot;

  if ((buf == NULL) || (len == 0U) || (len > BLE_TXQ_SIZE) || (s_q_cnt >= BLE_TXQ_DEPTH))
  {
    return false;
  }

  slot = s_q_head;
  memcpy(s_q[slot], buf, len);
  s_q_len[slot] = len;
  s_q_head = (uint8_t)((s_q_head + 1U) % BLE_TXQ_DEPTH);
  s_q_cnt++;
  return true;
}

/**
  * 函    数：每圈搬一帧出去（Uart_Write 是阻塞发送，一次只搬一帧免得卡主循环）
  */
static void ble_tx_drain(void)
{
  if (s_q_cnt == 0U)
  {
    return;
  }
  Uart_Write(BLE_UART_CH, s_q[s_q_tail], s_q_len[s_q_tail]);
  s_q_len[s_q_tail] = 0U;
  s_q_tail = (uint8_t)((s_q_tail + 1U) % BLE_TXQ_DEPTH);
  s_q_cnt--;
}

/**
  * 函    数：把收到的字节追加到 AT 回读缓冲
  */
static void ble_at_collect(void)
{
  uint16_t room;
  uint16_t got;

  if (s_at != BLE_AT_WAIT)
  {
    return;
  }

  room = (uint16_t)(sizeof(s_at_reply) - 1U - s_at_reply_len);
  if (room == 0U)
  {
    s_at_reply_len = 0U;          /* 满了从头再来，只看最新一段 */
    room = (uint16_t)(sizeof(s_at_reply) - 1U);
  }

  got = Uart_Read(BLE_UART_CH, (uint8_t *)s_at_reply + s_at_reply_len, room);
  if (got > 0U)
  {
    s_at_reply_len = (uint8_t)(s_at_reply_len + got);
    s_at_reply[s_at_reply_len] = '\0';
    Timer_Reset(&s_t_at);         /* 有回应就顺延超时 */
  }
}

/**
  * 函    数：AT 状态机：+++ -> 命令 -> 等 OK -> AT+EXIT
  */
static void ble_at_task(void)
{
  switch (s_at)
  {
  case BLE_AT_ENTER:
    if (Timer_Timeout(&s_t_at, BLE_AT_SETTLE_MS))
    {
      Uart_Printf(BLE_UART_CH, "%s\r\n", s_at_cmd);
      s_at = BLE_AT_WAIT;
      Timer_Reset(&s_t_at);
    }
    break;

  case BLE_AT_WAIT:
    if ((strstr(s_at_reply, "OK") != NULL) || (Timer_Timeout(&s_t_at, BLE_AT_REPLY_MS) != 0U))
    {
      Uart_Write(BLE_UART_CH, (const uint8_t *)"AT+EXIT\r\n", 9U);
      s_at = BLE_AT_EXIT;
      Timer_Reset(&s_t_at);
    }
    break;

  case BLE_AT_EXIT:
    if (Timer_Timeout(&s_t_at, BLE_AT_EXIT_MS))
    {
      s_at = BLE_AT_IDLE;
      Uart_FlushRx(BLE_UART_CH);  /* 丢掉 AT 期间的杂字节，别当用户数据 */
      (void)strcpy(s_info, "at done");
    }
    break;

  case BLE_AT_IDLE:
  default:
    break;
  }
}

/**
  * 函    数：起来之前收到的都是模块自己的打印，读掉丢弃免得堵缓冲
  */
static void ble_drop_rx(void)
{
  uint8_t junk[16];
  uint8_t rounds = 0U;

  /* 上限 64 次（最多清 1KB）：模块一直吐字节时也不能把主循环卡住 */
  while ((Uart_Available(BLE_UART_CH) > 0U) && (rounds < 64U))
  {
    rounds++;
    if (Uart_Read(BLE_UART_CH, junk, (uint16_t)sizeof(junk)) == 0U)
    {
      break;
    }
  }
}

/* ==================== 对外接口 ==================== */

void Ble_Init(void)
{
  s_state = BLE_ST_BOOT;
  s_q_head = 0U;
  s_q_tail = 0U;
  s_q_cnt = 0U;
  s_at = BLE_AT_IDLE;
  s_at_cmd[0] = '\0';
  s_at_reply[0] = '\0';
  s_at_reply_len = 0U;
  (void)strcpy(s_info, "booting");

  Uart_FlushRx(BLE_UART_CH);
  Timer_Reset(&s_t_state);
}

void Ble_Task(void)
{
  uint8_t  rx[BLE_RX_CHUNK];
  uint16_t n;

  switch (s_state)
  {
  case BLE_ST_BOOT:
    if (Timer_Timeout(&s_t_state, BLE_BOOT_MS))
    {
      Uart_Write(BLE_UART_CH, (const uint8_t *)BLE_WAKE_STR,
                 (uint16_t)(sizeof(BLE_WAKE_STR) - 1U));
      s_state = BLE_ST_WAKE_WAIT;
      Timer_Reset(&s_t_state);
      (void)strcpy(s_info, "wake sent");
    }
    break;

  case BLE_ST_WAKE_WAIT:
    if (Timer_Timeout(&s_t_state, BLE_WAKE_WAIT_MS))
    {
      ble_drop_rx();
      s_state = BLE_ST_READY;
      (void)strcpy(s_info, "ready");
    }
    break;

  case BLE_ST_READY:
  case BLE_ST_IDLE:
  default:
    break;
  }

  ble_at_collect();
  ble_at_task();

  if (s_state != BLE_ST_READY)
  {
    ble_drop_rx();
    return;
  }

  /* AT 期间不透传：`+++` 和 AT 回显都不能当用户数据发出去 */
  if (s_at != BLE_AT_IDLE)
  {
    return;
  }

  ble_tx_drain();

  /* 透传模式：收到的字节就是用户数据，读一批交给回调 */
  n = Uart_Read(BLE_UART_CH, rx, BLE_RX_CHUNK);
  if ((n > 0U) && (s_rx_cb != NULL))
  {
    s_rx_cb(rx, n);
  }
}

bool Ble_Ready(void)
{
  return (bool)((s_state == BLE_ST_READY) && (s_at == BLE_AT_IDLE));
}

const char *Ble_StateStr(void)
{
  switch (s_state)
  {
  case BLE_ST_BOOT:
    return "boot";
  case BLE_ST_WAKE_WAIT:
    return "wake";
  case BLE_ST_READY:
    return (s_at != BLE_AT_IDLE) ? "at" : "ready";
  case BLE_ST_IDLE:
  default:
    return "idle";
  }
}

bool Ble_Send(const uint8_t *buf, uint16_t len)
{
  if ((s_state != BLE_ST_READY) || (s_at != BLE_AT_IDLE))
  {
    (void)strcpy(s_info, "not ready");
    return false;
  }
  return ble_tx_enqueue(buf, len);
}

void Ble_SetRxHandler(void (*cb)(const uint8_t *data, uint16_t len))
{
  s_rx_cb = cb;
}

const char *Ble_Info(void)
{
  return s_info;
}

void Ble_Rewake(void)
{
  if (s_state == BLE_ST_READY)
  {
    Uart_Write(BLE_UART_CH, (const uint8_t *)BLE_WAKE_STR,
               (uint16_t)(sizeof(BLE_WAKE_STR) - 1U));
    (void)strcpy(s_info, "rewake");
  }
}

int Ble_AtCmd(const char *cmd)
{
  if ((cmd == NULL) || (cmd[0] == '\0'))
  {
    return -1;
  }
  if (s_state != BLE_ST_READY)
  {
    return -1;
  }
  if (s_at != BLE_AT_IDLE)
  {
    return -1;                       /* 一次只跑一条，避免 ++ / AT 交错 */
  }
  if (strlen(cmd) >= BLE_AT_CMD_MAX)
  {
    return -1;
  }

  (void)strcpy(s_at_cmd, cmd);
  s_at_reply[0] = '\0';
  s_at_reply_len = 0U;

  Uart_Write(BLE_UART_CH, (const uint8_t *)"+++", 3U);
  s_at = BLE_AT_ENTER;
  Timer_Reset(&s_t_at);
  return 0;
}

const char *Ble_LastReply(void)
{
  return s_at_reply;
}

int Ble_SelfTest(void)
{
  int r = 0;

  /* 唤醒串必须 >=30 字节：模块小于这个长度不认，串口一直是关的 */
  if (strlen(BLE_WAKE_STR) < 30U)
  {
    (void)strcpy(s_info, "wake str too short");
    r = -1;
  }
  if ((BLE_TXQ_SIZE == 0U) || (BLE_TXQ_SIZE > 512U))
  {
    r = -1;
  }
  if (BLE_AT_CMD_MAX < 16U)
  {
    r = -1;
  }

  printf("[BLE] wakelen=%u txq=%u x %u\r\n", (unsigned)strlen(BLE_WAKE_STR),
         (unsigned)BLE_TXQ_DEPTH, (unsigned)BLE_TXQ_SIZE);
  return r;
}

const rl_driver_t RlDrv_Ble =
{
  "ble",
  Ble_Init,
  Ble_Task,
  Ble_Ready,
  Ble_StateStr,
  Ble_Send,
  Ble_Info
};
