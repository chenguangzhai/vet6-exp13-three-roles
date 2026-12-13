/**
  * @file    radiolink.c
  * @brief   串口链路调度：按槽位记录 owner、非阻塞切换（选通 + 复位 + 启动）
  *
  * 三条串口各挂两个模块，靠 PB0/PB1/PB2 选通，电气上互斥。切换流程：
  *   1) 槽位 owner 立刻置空（原来的 LoRa_Task/Cell_Task 由 Role 按 Active 门控，自动停）；
  *   2) 拨选通脚，拉高复位脚；
  *   3) 脉宽到点拉低复位脚，再等稳定时间；
  *   4) 槽位 owner 换成新模块，调用它的 init()。
  * 全程不阻塞：脉宽和稳定时间都用 Timer_Timeout 在主循环里数。
  */
#include "radiolink.h"

#include <stdio.h>
#include <string.h>

#include "main.h"
#include "board.h"
#include "board_module.h"
#include "uart_app.h"

#include "lora.h"
#include "cell.h"
#include "esp12.h"
#include "ble.h"
#include "zigbee.h"
#include "bc260y.h"

#define RL_SETTLE_MS   50U    /* 复位释放后给模块的起振时间 */

/* ==================== LoRa / 4G 适配层 ==================== */

/* LoRa 与 4G 是既有模块，实现不动：初始化在 Role_Init、任务在 Role_Task，
   这里只包一层满足 rl_driver_t，用于状态查询和安全发送。 */
static void lora_init_adp(void)
{
}

static void lora_task_adp(void)
{
}

static bool lora_ready_adp(void)
{
  return LoRa_Ready();
}

static const char *lora_state_adp(void)
{
  return LoRa_StateStr();
}

static bool lora_send_adp(const uint8_t *buf, uint16_t len)
{
  static char s_json[LORA_JSON_MAX + 1U];

  if (len > LORA_JSON_MAX)
  {
    return false;
  }
  memcpy(s_json, buf, len);
  s_json[len] = '\0';
  return LoRa_SendJson(s_json);      /* 走它自己的发送队列，别绕过 */
}

static const char *lora_info_adp(void)
{
  return LoRa_Info();
}

static const rl_driver_t s_drv_lora =
{
  "lora",
  lora_init_adp,
  lora_task_adp,
  lora_ready_adp,
  lora_state_adp,
  lora_send_adp,
  lora_info_adp
};

static void cell_init_adp(void)
{
}

static void cell_task_adp(void)
{
}

static bool cell_ready_adp(void)
{
  return Cell_Ready();
}

static const char *cell_state_adp(void)
{
  return Cell_StateStr();
}

static bool cell_send_adp(const uint8_t *buf, uint16_t len)
{
  static char s_pub[192];

  if (len >= (uint16_t)sizeof(s_pub))
  {
    return false;
  }
  memcpy(s_pub, buf, len);
  s_pub[len] = '\0';
  return Cell_Publish(s_pub);
}

static const char *cell_info_adp(void)
{
  return Cell_StateStr();
}

static const rl_driver_t s_drv_cell =
{
  "4g",
  cell_init_adp,
  cell_task_adp,
  cell_ready_adp,
  cell_state_adp,
  cell_send_adp,
  cell_info_adp
};

/* ==================== 槽位描述表 ==================== */

typedef struct
{
  rl_mod_t      mod;
  rl_slot_t     slot;
  BoardModule_t bm;          /* 选通枚举 */
  GPIO_TypeDef *rst_port;
  uint16_t      rst_pin;
  uint16_t      rst_ms;      /* 复位脉宽（对齐官方例程） */
  uart_ch_t     ch;          /* 共用的那路串口 */
  const rl_driver_t *drv;
} rl_desc_t;

static const rl_desc_t s_desc[] =
{
  { RL_MOD_WIFI,   RL_SLOT_WIFI_BLE,    BOARD_MODULE_WIFI,   WIFI_RST_GPIO_Port,   WIFI_RST_Pin,   200U, UART_WIFI, &RlDrv_Wifi },
  { RL_MOD_BLE,    RL_SLOT_WIFI_BLE,    BOARD_MODULE_BLE,    BLE_RST_GPIO_Port,    BLE_RST_Pin,    500U, UART_WIFI, &RlDrv_Ble  },
  { RL_MOD_LORA,   RL_SLOT_LORA_ZIGBEE, BOARD_MODULE_LORA,   LORA_RST_GPIO_Port,   LORA_RST_Pin,    50U, UART_LORA, &s_drv_lora },
  { RL_MOD_ZIGBEE, RL_SLOT_LORA_ZIGBEE, BOARD_MODULE_ZIGBEE, ZIGBEE_RST_GPIO_Port, ZIGBEE_RST_Pin,  20U, UART_LORA, &RlDrv_Zigbee },
  { RL_MOD_4G,     RL_SLOT_4G_NB,       BOARD_MODULE_4G,     RST_4G_GPIO_Port,     RST_4G_Pin,      50U, UART_4G,   &s_drv_cell },
  { RL_MOD_NB,     RL_SLOT_4G_NB,       BOARD_MODULE_NB,     NB_RST_GPIO_Port,     NB_RST_Pin,      50U, UART_4G,   &RlDrv_Nb   },
};

#define RL_DESC_COUNT  (sizeof(s_desc) / sizeof(s_desc[0]))

/* ==================== 状态 ==================== */

static rl_mod_t s_owner[RL_SLOT_NUM];
static rl_mod_t s_pending;     /* 正在切换到的模块，RL_MOD_NONE = 没在切 */
static uint8_t  s_phase;       /* 0 空闲 / 1 复位脉宽中 / 2 等稳定 */
static uint32_t s_t_sw;

/* ==================== 内部工具 ==================== */

/**
  * 函    数：按模块号查槽位描述
  */
static const rl_desc_t *desc_find(rl_mod_t mod)
{
  uint8_t i;

  for (i = 0U; i < RL_DESC_COUNT; i++)
  {
    if (s_desc[i].mod == mod)
    {
      return &s_desc[i];
    }
  }
  return NULL;
}

/* ==================== 对外接口 ==================== */

bool RadioLink_Init(void)
{
  s_owner[RL_SLOT_WIFI_BLE]    = RL_MOD_NONE;
  s_owner[RL_SLOT_LORA_ZIGBEE] = RL_MOD_LORA;   /* 硬件默认 PB1=0 */
  s_owner[RL_SLOT_4G_NB]       = RL_MOD_4G;     /* 硬件默认 PB2=0 */

  s_pending = RL_MOD_NONE;
  s_phase = 0U;

  /* 复位脚全低、选通回默认，保证开机态确定（不清的话复位脚可能是浮空高） */
  Board_ModuleSafeDefault();
  return true;
}

bool RadioLink_Select(rl_mod_t mod)
{
  const rl_desc_t *d = desc_find(mod);

  if (d == NULL)
  {
    return false;
  }
  if (s_owner[d->slot] == mod)
  {
    return true;                        /* 已经是它了，不折腾 */
  }
  if (s_phase != 0U)
  {
    return false;                       /* 正在切另一个，别插队 */
  }

  /* 先把槽位置空：Role 里被 Active() 门控的老任务这一圈就停 */
  s_owner[d->slot] = RL_MOD_NONE;
  s_pending = mod;
  s_phase = 1U;

  Uart_FlushRx(d->ch);                  /* 老模块的残字节不能留给新模块 */
  Board_ModuleSelect(d->bm);            /* 拨选通脚，瞬时 */
  HAL_GPIO_WritePin(d->rst_port, d->rst_pin, GPIO_PIN_SET);
  Timer_Reset(&s_t_sw);
  return true;
}

void RadioLink_Task(void)
{
  const rl_desc_t *d;
  uint8_t i;

  if (s_phase == 1U)
  {
    d = desc_find(s_pending);
    if (d == NULL)
    {
      s_phase = 0U;
      s_pending = RL_MOD_NONE;
    }
    else if (Timer_Timeout(&s_t_sw, d->rst_ms) != 0U)
    {
      HAL_GPIO_WritePin(d->rst_port, d->rst_pin, GPIO_PIN_RESET);
      s_phase = 2U;
      Timer_Reset(&s_t_sw);
    }
  }
  else if (s_phase == 2U)
  {
    d = desc_find(s_pending);
    if ((d != NULL) && (Timer_Timeout(&s_t_sw, RL_SETTLE_MS) != 0U))
    {
      Uart_FlushRx(d->ch);
      s_owner[d->slot] = s_pending;
      if (d->drv->init != NULL)
      {
        d->drv->init();
      }
      s_pending = RL_MOD_NONE;
      s_phase = 0U;
    }
  }

  /* 驱动当前 owner。LoRa/4G 的 task 是空壳（真驱动在 Role_Task 里） */
  for (i = 0U; i < RL_SLOT_NUM; i++)
  {
    d = desc_find(s_owner[i]);
    if ((d != NULL) && (d->drv->task != NULL))
    {
      d->drv->task();
    }
  }
}

rl_mod_t RadioLink_Owner(rl_slot_t slot)
{
  if ((uint32_t)slot >= (uint32_t)RL_SLOT_NUM)
  {
    return RL_MOD_NONE;
  }
  return s_owner[slot];
}

bool RadioLink_Active(rl_mod_t mod)
{
  const rl_desc_t *d = desc_find(mod);

  if (d == NULL)
  {
    return false;
  }
  return (bool)(s_owner[d->slot] == mod);
}

bool RadioLink_Ready(rl_mod_t mod)
{
  const rl_desc_t *d = desc_find(mod);

  if ((d == NULL) || (s_owner[d->slot] != mod) || (d->drv->ready == NULL))
  {
    return false;
  }
  return d->drv->ready();
}

bool RadioLink_Send(rl_mod_t mod, const uint8_t *buf, uint16_t len)
{
  const rl_desc_t *d = desc_find(mod);

  if ((d == NULL) || (buf == NULL) || (len == 0U))
  {
    return false;
  }
  if (s_owner[d->slot] != mod)
  {
    return false;                       /* 不是它占着槽位，串口不给它 */
  }
  if (d->drv->send == NULL)
  {
    return false;
  }
  return d->drv->send(buf, len);
}

void RadioLink_SetRxHandler(rl_mod_t mod, void (*cb)(const uint8_t *data, uint16_t len))
{
  /* LoRa / 4G 的接收回调仍由 Role 用它们自己的接口挂，这里只管新模块 */
  switch (mod)
  {
  case RL_MOD_WIFI:
    Esp12_SetRxHandler(cb);
    break;
  case RL_MOD_BLE:
    Ble_SetRxHandler(cb);
    break;
  case RL_MOD_ZIGBEE:
    Zigbee_SetRxHandler(cb);
    break;
  case RL_MOD_NB:
    Nb_SetRxHandler(cb);
    break;
  default:
    break;
  }
}

const char *RadioLink_ModName(rl_mod_t mod)
{
  switch (mod)
  {
  case RL_MOD_WIFI:
    return "wifi";
  case RL_MOD_BLE:
    return "ble";
  case RL_MOD_LORA:
    return "lora";
  case RL_MOD_ZIGBEE:
    return "zigbee";
  case RL_MOD_4G:
    return "4g";
  case RL_MOD_NB:
    return "nb";
  case RL_MOD_NONE:
  default:
    return "none";
  }
}

bool RadioLink_ParseMod(const char *s, rl_mod_t *out)
{
  if ((s == NULL) || (out == NULL))
  {
    return false;
  }

  if (strcmp(s, "wifi") == 0)
  {
    *out = RL_MOD_WIFI;
  }
  else if ((strcmp(s, "ble") == 0) || (strcmp(s, "bluetooth") == 0))
  {
    *out = RL_MOD_BLE;
  }
  else if (strcmp(s, "lora") == 0)
  {
    *out = RL_MOD_LORA;
  }
  else if ((strcmp(s, "zigbee") == 0) || (strcmp(s, "zb") == 0))
  {
    *out = RL_MOD_ZIGBEE;
  }
  else if ((strcmp(s, "4g") == 0) || (strcmp(s, "cell") == 0))
  {
    *out = RL_MOD_4G;
  }
  else if ((strcmp(s, "nb") == 0) || (strcmp(s, "nbi") == 0))
  {
    *out = RL_MOD_NB;
  }
  else if (strcmp(s, "none") == 0)
  {
    *out = RL_MOD_NONE;
  }
  else
  {
    return false;
  }
  return true;
}

void RadioLink_Status(void)
{
  static const char *s_slot_name[RL_SLOT_NUM] = { "usart2", "usart3", "uart4" };
  const rl_desc_t *d;
  uint8_t i;

  for (i = 0U; i < RL_SLOT_NUM; i++)
  {
    rl_mod_t m = s_owner[i];

    d = desc_find(m);
    if ((d != NULL) && (d->drv->state != NULL))
    {
      printf("[LINK] %s: %-6s state=%-6s ready=%s\r\n",
             s_slot_name[i], RadioLink_ModName(m), d->drv->state(),
             (d->drv->ready != NULL && d->drv->ready()) ? "yes" : "no");
    }
    else
    {
      printf("[LINK] %s: %-6s (no driver)\r\n", s_slot_name[i], RadioLink_ModName(m));
    }
  }

  if (s_phase != 0U)
  {
    printf("[LINK] switching to %s (phase %u)\r\n",
           RadioLink_ModName(s_pending), (unsigned)s_phase);
  }
}

int RadioLink_SelfTest(void)
{
  int r = 0;
  rl_mod_t m = RL_MOD_NONE;
  uint8_t i;

  /* 每个模块都必须能映射到槽位，名字必须能双向解析 */
  for (i = 0U; i < RL_DESC_COUNT; i++)
  {
    if (desc_find(s_desc[i].mod) != &s_desc[i])
    {
      printf("[LINK] desc broken at %u\r\n", (unsigned)i);
      r = -1;
    }
    if ((RadioLink_ParseMod(RadioLink_ModName(s_desc[i].mod), &m) == false) ||
        (m != s_desc[i].mod))
    {
      printf("[LINK] parse broken for %s\r\n", RadioLink_ModName(s_desc[i].mod));
      r = -1;
    }
  }

  /* 各驱动自己的纯软件自检（组包/解析），不碰串口 */
  if (Esp12_SelfTest() != 0)
  {
    r = -1;
  }
  if (Ble_SelfTest() != 0)
  {
    r = -1;
  }
  if (Zigbee_SelfTest() != 0)
  {
    r = -1;
  }
  if (Nb_SelfTest() != 0)
  {
    r = -1;
  }

  return r;
}
