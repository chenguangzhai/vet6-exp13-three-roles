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

#define RL_SETTLE_MS   RL_CFG_SETTLE_MS   /* 复位释放后给模块的起振时间（radiolink.h 可配） */

/* ==================== LoRa / 4G 适配层 ==================== */

/* LoRa 与 4G 是既有模块，实现不动：开机初始化在 Role_Init、任务在 Role_Task。
   但 Select 切换时会硬件复位模块，驱动状态机必须跟着重来——所以 init 适配
   必须真的调 LoRa_Init()/Cell_Init()（两者都是"状态机归零 + 重新握手"）。 */
static void lora_init_adp(void)
{
  LoRa_Init();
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
  Cell_Init();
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
  { RL_MOD_WIFI,   RL_SLOT_WIFI_BLE,    BOARD_MODULE_WIFI,   WIFI_RST_GPIO_Port,   WIFI_RST_Pin,   (uint16_t)RL_CFG_RST_WIFI_MS,   UART_WIFI, &RlDrv_Wifi },
  { RL_MOD_BLE,    RL_SLOT_WIFI_BLE,    BOARD_MODULE_BLE,    BLE_RST_GPIO_Port,    BLE_RST_Pin,    (uint16_t)RL_CFG_RST_BLE_MS,    UART_WIFI, &RlDrv_Ble  },
  { RL_MOD_LORA,   RL_SLOT_LORA_ZIGBEE, BOARD_MODULE_LORA,   LORA_RST_GPIO_Port,   LORA_RST_Pin,   (uint16_t)RL_CFG_RST_LORA_MS,   UART_LORA, &s_drv_lora },
  { RL_MOD_ZIGBEE, RL_SLOT_LORA_ZIGBEE, BOARD_MODULE_ZIGBEE, ZIGBEE_RST_GPIO_Port, ZIGBEE_RST_Pin, (uint16_t)RL_CFG_RST_ZIGBEE_MS, UART_LORA, &RlDrv_Zigbee },
  { RL_MOD_4G,     RL_SLOT_4G_NB,       BOARD_MODULE_4G,     RST_4G_GPIO_Port,     RST_4G_Pin,     (uint16_t)RL_CFG_RST_4G_MS,     UART_4G,   &s_drv_cell },
  { RL_MOD_NB,     RL_SLOT_4G_NB,       BOARD_MODULE_NB,     NB_RST_GPIO_Port,     NB_RST_Pin,     (uint16_t)RL_CFG_RST_NB_MS,     UART_4G,   &RlDrv_Nb   },
};

#define RL_DESC_COUNT  (sizeof(s_desc) / sizeof(s_desc[0]))

/* ==================== 状态 ==================== */

static rl_mod_t s_owner[RL_SLOT_NUM];
static rl_mod_t s_pending;     /* 正在切换到的模块，RL_MOD_NONE = 没在切 */
static uint8_t  s_phase;       /* 0 空闲 / 1 复位脉宽中 / 2 等稳定 */
static uint32_t s_t_sw;

/* 编译期配置（radiolink.h 的 RL_CFG_*_SLOT）：每个槽位开机归谁 */
static const rl_mod_t s_cfg[RL_SLOT_NUM] =
{
  RL_CFG_WIFI_BLE_SLOT,
  RL_CFG_LORA_ZIGBEE_SLOT,
  RL_CFG_4G_NB_SLOT
};

/* 配置与硬件默认选通不符、还需补切的槽位（RL_MOD_NONE = 不用切） */
static rl_mod_t s_boot[RL_SLOT_NUM];

/* 宏填了别槽位的模块时置 1：开机打印一行，link 状态里也标出来 */
static uint8_t s_cfg_bad;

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

/**
  * 函    数：某槽位在 Board_ModuleSafeDefault() 之后被硬件默认选中的模块
  */
static rl_mod_t slot_hw_default(rl_slot_t slot)
{
  switch (slot)
  {
  case RL_SLOT_WIFI_BLE:
    return RL_MOD_WIFI;                                     /* PB0 = 0 */
  case RL_SLOT_LORA_ZIGBEE:
    return RL_MOD_LORA;                                     /* PB1 = 0 */
  case RL_SLOT_4G_NB:
  default:
    return RL_MOD_4G;                                       /* PB2 = 0 */
  }
}

/* ==================== 对外接口 ==================== */

bool RadioLink_Init(void)
{
  uint8_t i;

  s_cfg_bad = 0U;

  for (i = 0U; i < RL_SLOT_NUM; i++)
  {
    const rl_desc_t *d = desc_find(s_cfg[i]);

    /* 宏只能填本槽位的模块；填错就退回硬件默认，不让一个笔误把两路串口搅在一起 */
    if ((d != NULL) && (d->slot != (rl_slot_t)i))
    {
      printf("[LINK] cfg slot%u = %s (belongs to another slot), fallback\r\n",
             (unsigned)i, RadioLink_ModName(s_cfg[i]));
      s_cfg_bad = 1U;
      s_owner[i] = slot_hw_default((rl_slot_t)i);
    }
    else
    {
      s_owner[i] = s_cfg[i];
    }
    s_boot[i] = RL_MOD_NONE;
  }

  s_pending = RL_MOD_NONE;
  s_phase = 0U;

  /* 复位脚全低、选通回默认，保证开机态确定（不清的话复位脚可能是浮空高） */
  Board_ModuleSafeDefault();

  /* 硬件默认选通是 WiFi(PB0=0) / LoRa(PB1=0) / 4G(PB2=0)。
     配置值与之不符的槽位记一笔，由 Task 按序补切（一次只推进一路）。 */
  for (i = 0U; i < RL_SLOT_NUM; i++)
  {
    if ((s_owner[i] != RL_MOD_NONE) && (s_owner[i] != slot_hw_default((rl_slot_t)i)))
    {
      s_boot[i] = s_owner[i];
    }
  }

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
  /* 同时取消本槽位开机补切：否则用户手动切到别的模块后，补切还会把槽位抢回去 */
  s_boot[d->slot] = RL_MOD_NONE;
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

  /* 编译期配置与硬件默认选通不符的槽位，按序补切（一次只推进一路，不抢切换时序） */
  if (s_phase == 0U)
  {
    for (i = 0U; i < RL_SLOT_NUM; i++)
    {
      if (s_boot[i] != RL_MOD_NONE)
      {
        rl_mod_t m = s_boot[i];

        s_boot[i] = RL_MOD_NONE;
        if (RadioLink_Select(m) == false)
        {
          s_boot[i] = m;                    /* 没被受理就留到下一圈 */
        }
        break;
      }
    }
  }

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
    if (d == NULL)
    {
      /* 防御：正常流程走不到（Select 已校验模块号），但别让状态机永久停在 2 */
      s_pending = RL_MOD_NONE;
      s_phase = 0U;
    }
    else if (Timer_Timeout(&s_t_sw, RL_SETTLE_MS) != 0U)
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

  printf("[LINK] cfg: usart2=%s usart3=%s uart4=%s%s\r\n",
         RadioLink_ModName(RL_CFG_WIFI_BLE_SLOT),
         RadioLink_ModName(RL_CFG_LORA_ZIGBEE_SLOT),
         RadioLink_ModName(RL_CFG_4G_NB_SLOT),
         (s_cfg_bad != 0U) ? "  <cfg broken, fallback applied>" : "");

  /* 现场看这两行就够：宏是几、实际生效的是谁 */
  printf("[LINK] LINK_USE_ZIGBEE=%u (0=LoRa 1=ZigBee, compiled)\r\n",
         (unsigned)LINK_USE_ZIGBEE);
  printf("[LINK] effective: usart2=%s usart3=%s uart4=%s\r\n",
         RadioLink_ModName(s_owner[0]), RadioLink_ModName(s_owner[1]),
         RadioLink_ModName(s_owner[2]));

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
  else
  {
    for (i = 0U; i < RL_SLOT_NUM; i++)
    {
      if (s_boot[i] != RL_MOD_NONE)
      {
        printf("[LINK] boot switch queued: %s (slot %u)\r\n",
               RadioLink_ModName(s_boot[i]), (unsigned)i);
      }
    }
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

  /* 编译期配置必须落在自己的槽位上（填错时 Init 会退回硬件默认，这里提前报出来） */
  for (i = 0U; i < RL_SLOT_NUM; i++)
  {
    const rl_desc_t *d = desc_find(s_cfg[i]);

    if ((d != NULL) && (d->slot != (rl_slot_t)i))
    {
      printf("[LINK] cfg slot%u = %s (wrong slot)\r\n", (unsigned)i, RadioLink_ModName(s_cfg[i]));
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
