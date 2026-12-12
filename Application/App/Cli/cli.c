/**
  * 命令台（USART1 115200，人读的那一路）
  *
  * 设计取舍：所有命令都必须是「打印一下就返回」，不许在命令里等外设。
  * 因为命令台跑在主循环里，卡住命令台就等于卡住喂狗和 LoRa/Modbus 状态机。
  * 需要等结果的操作（比如继电器写入、电机动作），只负责下单，结果看日志或
  * 再敲一次 `sensor` / `motor` 查询。
  *
  * 2026-12-12 按官方实验 13 方案重写：命令集从「模块调试」扩到「角色 + 传感器
  * + 继电器 + 电机 + LoRa + 4G/MQTT + 自检」，旧的 knob/ml307 两条命令被
  * adc/cell 取代（旋钮模块 Adc_Knob 与新的 ADC-DMA 扫描冲突，已停用）。
  */
#include "cli.h"

#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <ctype.h>

#include "uart_app.h"        /* 收行 + printf 落地到日志口 */
#include "board.h"           /* LED / 计时 */
#include "flash_param.h"     /* 掉电参数 */
#include "rc522.h"           /* 读卡 */
#include "buzzer.h"          /* 蜂鸣器 */
#include "pwm_light.h"       /* PA0 调光 PWM */

#include "role.h"            /* 当前角色 */
#include "adc.h"            /* ADC_DMA_CH_NUM / g_adc_dma_buf 三通道顺序 */
#include "adc_sensor.h"      /* PC0 光照 / PC1 烟雾 */
#include "adc_key.h"         /* PC2 矩阵按键 */
#include "sensor.h"          /* RS485 传感器 + 继电器 */
#include "servo_motor.h"     /* 0xFA 步进电机 */
#include "rs485_bus.h"       /* RS485 总线状态 */
#include "modbus_rtu.h"      /* Modbus 主站状态 */
#include "lora.h"            /* LoRa255 */
#include "cell.h"            /* 4G / MQTT */
#include "json_util.h"       /* JSON 组包 */

#define CLI_ECHO        0U    /* 1 = 回显输入字符 */
#define CLI_ARG_MAX     6U
#define CLI_READ_CHUNK  32U   /* 每次最多吃这么多字节，别把主循环饿住 */

typedef struct
{
  const char *name;                    /* 命令字，小写 */
  void (*handler)(int argc, char **argv);
  const char *help;                    /* help 里显示的一行说明 */
} cli_cmd_t;

static void Cmd_Help(int argc, char **argv);
static void Cmd_Stat(int argc, char **argv);
static void Cmd_Fp(int argc, char **argv);
static void Cmd_Role(int argc, char **argv);
static void Cmd_Adc(int argc, char **argv);
static void Cmd_Sensor(int argc, char **argv);
static void Cmd_Relay(int argc, char **argv);
static void Cmd_Motor(int argc, char **argv);
static void Cmd_Lora(int argc, char **argv);
static void Cmd_Cell(int argc, char **argv);
static void Cmd_Json(int argc, char **argv);
static void Cmd_SelfTest(int argc, char **argv);
static void Cmd_Rfid(int argc, char **argv);
static void Cmd_RfidRead(int argc, char **argv);
static void Cmd_Beep(int argc, char **argv);
static void Cmd_Led(int argc, char **argv);
static void Cmd_Pwm(int argc, char **argv);

static const cli_cmd_t s_cmds[] =
{
  {"help",   Cmd_Help,   "列出全部命令"},
  {"stat",   Cmd_Stat,   "总览：角色/各模块状态/参数"},
  {"role",   Cmd_Role,   "打印当前角色与模块状态"},
  {"adc",    Cmd_Adc,    "adc：raw/mv/lux/ppm/按键"},
  {"sensor", Cmd_Sensor, "打印温湿度/光照/烟雾/继电器状态"},
  {"relay",  Cmd_Relay,  "relay|relay di|relay do 读；relay <0-3> <0|1> 写"},
  {"motor",  Cmd_Motor,  "motor 查；motor <0|1|2|3>|home|stop|left|right|abs <坐标>"},
  {"lora",   Cmd_Lora,   "lora 状态；lora send <json> 透传"},
  {"cell",   Cmd_Cell,   "cell 状态；cell pub <json> 发一条"},
  {"mqtt",   Cmd_Cell,   "mqtt status；mqtt pub <json>（同上，取自官方命令名）"},
  {"json",   Cmd_Json,   "json：组一条采集报文看格式"},
  {"selftest", Cmd_SelfTest, "selftest 跑全部自检；selftest <模块>"},
  {"fp",     Cmd_Fp,     "fp 读参数；fp set <id> 改设备号并保存"},
  {"rfid",   Cmd_Rfid,   "打印当前卡 UID（读轮询缓存）"},
  {"rfidread", Cmd_RfidRead, "rfidread [块0-63] 认证读一块（KEY=FFFFFF）"},
  {"beep",   Cmd_Beep,   "响两声"},
  {"led",    Cmd_Led,    "led <1-3> 翻转对应 LED"},
  {"pwm",    Cmd_Pwm,    "pwm 读亮度；pwm <0-100> 设 PA0 占空比"},
};

#define CLI_CMD_COUNT  (sizeof(s_cmds) / sizeof(s_cmds[0]))

static char     s_line[CLI_LINE_MAX];
static uint16_t s_len;
static uint8_t  s_overflow;   /* 本行超长：丢弃到换行为止 */

/* ==================== 小工具 ==================== */

static uint8_t cli_ieq(const char *a, const char *b)
{
  while ((*a != '\0') && (*b != '\0'))
  {
    if (tolower((unsigned char)*a) != tolower((unsigned char)*b))
    {
      return 0U;
    }
    a++;
    b++;
  }
  return (uint8_t)((*a == '\0') && (*b == '\0')) ? 1U : 0U;
}

static int32_t cli_to_int(const char *s, int32_t max)
{
  char *end = NULL;
  long v;

  if ((s == NULL) || (*s == '\0'))
  {
    return -1;
  }
  v = strtol(s, &end, 10);
  if ((end == NULL) || (*end != '\0') || (v < 0L) || (v > (long)max))
  {
    return -1;
  }
  return (int32_t)v;
}

static const char *cli_bool(bool v)
{
  return v ? "yes" : "no";
}

/* ==================== 命令实现 ==================== */

static void Cmd_Help(int argc, char **argv)
{
  uint32_t i;

  (void)argc;
  (void)argv;

  printf("[CLI] role=%s, commands:\r\n", Role_Name());
  for (i = 0U; i < CLI_CMD_COUNT; i++)
  {
    printf("  %-9s %s\r\n", s_cmds[i].name, s_cmds[i].help);
  }
}

static void Cmd_Stat(int argc, char **argv)
{
  const fp_params_t *p = FlashParam_Get();
  const sensor_data_t *d = Sensor_Data();

  (void)argc;
  (void)argv;

  printf("[CLI] role=%s uptime=%lus fp_id=%u period=%ums\r\n",
         Role_Name(), (unsigned long)(Board_Millis() / 1000U),
         (unsigned)p->device_id, (unsigned)p->report_ms);
  printf("[CLI] lora=%s cell=%s rs485_owner=%u modbus=%s\r\n",
         LoRa_StateStr(), Cell_StateStr(),
         (unsigned)Rs485Bus_Owner(),
         Modbus_Busy() ? "busy" : "idle");
  printf("[CLI] adc lux=%lu ppm=%u mv=%u/%u/%u\r\n",
         (unsigned long)Adc_Sensor_Lux(), (unsigned)Adc_Sensor_SmokePpm(),
         (unsigned)Adc_Sensor_Mv(ADC_IDX_LUX),
         (unsigned)Adc_Sensor_Mv(ADC_IDX_SMOKE),
         (unsigned)Adc_Sensor_Mv(ADC_IDX_KEY));
  if (d != NULL)
  {
    printf("[CLI] air temp=%.1f hum=%.1f valid=0x%02X\r\n",
           (double)d->temp_c, (double)d->humi_pct, (unsigned)d->valid_mask);
  }
  printf("[CLI] relay DI=0x%X DO=0x%X valid=%s\r\n",
         (unsigned)Sensor_RelayDI(), (unsigned)Sensor_RelayDO(),
         cli_bool(Sensor_RelayValid()));
}

static void Cmd_Role(int argc, char **argv)
{
  (void)argc;
  (void)argv;
  Role_Print();
}

static void Cmd_Adc(int argc, char **argv)
{
  uint8_t i;

  (void)argc;
  (void)argv;

  for (i = 0U; i < ADC_DMA_CH_NUM; i++)
  {
    printf("[CLI] adc%u raw=%u mv=%umV\r\n",
           (unsigned)i,
           (unsigned)Adc_Sensor_Raw(i),
           (unsigned)Adc_Sensor_Mv(i));
  }
  printf("[CLI] lux=%lu ppm=%u key=%s(%d)\r\n",
         (unsigned long)Adc_Sensor_Lux(),
         (unsigned)Adc_Sensor_SmokePpm(),
         AdcKey_Str(AdcKey_Peek()), (int)AdcKey_Peek());
}

static void Cmd_Sensor(int argc, char **argv)
{
  const sensor_data_t *d = Sensor_Data();

  (void)argc;
  (void)argv;

  if (d == NULL)
  {
    printf("[CLI] sensor: not ready\r\n");
    return;
  }
  printf("[CLI] sensor t=%.1fC h=%.1f%% lux=%lu smoke=%uppm\r\n",
         (double)d->temp_c, (double)d->humi_pct,
         (unsigned long)d->lux, (unsigned)d->smoke_ppm);
  printf("[CLI] sensor co2=%u o2=%.1f%% press=%.1f pm25=%u pm10=%u\r\n",
         (unsigned)d->co2_ppm, (double)d->o2_pct, (double)d->pressure,
         (unsigned)d->pm25, (unsigned)d->pm10);
  printf("[CLI] sensor valid=0x%02X age=%lums relay DI=0x%X DO=0x%X\r\n",
         (unsigned)d->valid_mask,
         (unsigned long)(Board_Millis() - d->timestamp_ms),
         (unsigned)Sensor_RelayDI(), (unsigned)Sensor_RelayDO());
}

static void Cmd_Relay(int argc, char **argv)
{
  int32_t ch;
  int32_t on;

  if (argc == 1)
  {
    printf("[CLI] relay DI=0x%X DO=0x%X valid=%s\r\n",
           (unsigned)Sensor_RelayDI(), (unsigned)Sensor_RelayDO(),
           cli_bool(Sensor_RelayValid()));
    return;
  }

  if ((argc == 2) && ((cli_ieq(argv[1], "di") == 1U) || (cli_ieq(argv[1], "do") == 1U)))
  {
    /* 方案 §7.13 的 relay di / relay do：单独读，便于只关心一路时少打字 */
    if (cli_ieq(argv[1], "di") == 1U)
    {
      printf("[CLI] relay DI=0x%X valid=%s\r\n",
             (unsigned)Sensor_RelayDI(), cli_bool(Sensor_RelayValid()));
    }
    else
    {
      printf("[CLI] relay DO=0x%X valid=%s\r\n",
             (unsigned)Sensor_RelayDO(), cli_bool(Sensor_RelayValid()));
    }
    return;
  }

  if (argc == 2)
  {
    /* relay mask <0-15>：一次写 4 路，bit0=COM0 */
    int32_t mask = cli_to_int(argv[1], 15);
    if (mask < 0)
    {
      printf("[CLI] usage: relay | relay di | relay do | relay <ch 0-3> <0|1> | relay mask <0-15>\r\n");
      return;
    }
    printf("[CLI] relay mask=0x%X %s\r\n", (unsigned)mask,
           Sensor_RelayWriteMask((uint8_t)mask) ? "queued" : "busy");
    return;
  }

  if ((argc == 3) && (cli_ieq(argv[1], "mask") == 1U))
  {
    int32_t mask = cli_to_int(argv[2], 15);
    if (mask < 0)
    {
      printf("[CLI] usage: relay mask <0-15>\r\n");
      return;
    }
    printf("[CLI] relay mask=0x%X %s\r\n", (unsigned)mask,
           Sensor_RelayWriteMask((uint8_t)mask) ? "queued" : "busy");
    return;
  }

  if (argc != 3)
  {
    printf("[CLI] usage: relay | relay di | relay do | relay <ch 0-3> <0|1> | relay mask <0-15>\r\n");
    return;
  }

  ch = cli_to_int(argv[1], 3);
  on = cli_to_int(argv[2], 1);
  if ((ch < 0) || (on < 0))
  {
    printf("[CLI] usage: relay <ch 0-3> <0|1>\r\n");
    return;
  }
  printf("[CLI] relay ch%ld -> %s %s\r\n", (long)ch, (on != 0) ? "ON" : "OFF",
         Sensor_RelayWrite((uint8_t)ch, on != 0) ? "queued" : "busy");
}

static void Cmd_Motor(int argc, char **argv)
{
  uint32_t tx, ack, err;

  if (argc == 1)
  {
    ServoMotor_Stats(&tx, &ack, &err);
    printf("[CLI] motor stat=%s pos=%ld busy=%s\r\n",
           ServoMotor_StatusStr(), (long)ServoMotor_Position(),
           cli_bool(ServoMotor_Busy()));
    printf("[CLI] motor frame tx=%lu ack=%lu err=%lu\r\n",
           (unsigned long)tx, (unsigned long)ack, (unsigned long)err);
    return;
  }

  if (cli_ieq(argv[1], "home") == 1U)
  {
    printf("[CLI] motor home %s\r\n", cli_bool(ServoMotor_Home()));
    return;
  }
  if (cli_ieq(argv[1], "stop") == 1U)
  {
    printf("[CLI] motor stop %s\r\n", cli_bool(ServoMotor_Stop()));
    return;
  }
  if (cli_ieq(argv[1], "left") == 1U)
  {
    printf("[CLI] motor left %s\r\n", cli_bool(ServoMotor_MoveAbs(MOTOR_POS_LEFT)));
    return;
  }
  if (cli_ieq(argv[1], "right") == 1U)
  {
    printf("[CLI] motor right %s\r\n", cli_bool(ServoMotor_MoveAbs(MOTOR_POS_RIGHT)));
    return;
  }
  if (cli_ieq(argv[1], "abs") == 1U)
  {
    /* motor abs <坐标>：脉冲坐标，可负（官方 0xFFFE7000 那种负数用十进制 -102400） */
    char *end = NULL;
    long  pos;

    if (argc < 3)
    {
      printf("[CLI] usage: motor abs <坐标>（int32，可负）\r\n");
      return;
    }
    pos = strtol(argv[2], &end, 10);
    if ((end == NULL) || (*end != '\0') || (pos < -2147483647L - 1L) || (pos > 2147483647L))
    {
      printf("[CLI] usage: motor abs <坐标>（int32，可负）\r\n");
      return;
    }
    printf("[CLI] motor abs %ld %s\r\n", pos,
           cli_bool(ServoMotor_MoveAbs((int32_t)pos)));
    return;
  }

  /* motor <value>：与 LoRa 下行 {"cmd":"motor","value":"x"} 同一条路径 */
  printf("[CLI] motor value=%s %s\r\n", argv[1],
         cli_bool(ServoMotor_HandleValue(argv[1])));
}

static void Cmd_Lora(int argc, char **argv)
{
  if ((argc >= 2) && (cli_ieq(argv[1], "send") == 1U))
  {
    if (argc < 3)
    {
      printf("[CLI] usage: lora send <json>（命令里不能带空格）\r\n");
      return;
    }
    if (!LoRa_Ready())
    {
      printf("[CLI] lora not ready (%s)\r\n", LoRa_StateStr());
      return;
    }
    printf("[CLI] lora send %s\r\n", cli_bool(LoRa_SendJson(argv[2])));
    return;
  }

  printf("[CLI] lora state=%s ready=%s\r\n",
         LoRa_StateStr(), cli_bool(LoRa_Ready()));
  printf("[CLI] lora info=%s\r\n", LoRa_Info());
}

static void Cmd_Cell(int argc, char **argv)
{
  uint32_t ok, err;

  if ((argc >= 2) && (cli_ieq(argv[1], "pub") == 1U))
  {
    if (argc < 3)
    {
      printf("[CLI] usage: cell pub <json>（命令里不能带空格）\r\n");
      return;
    }
    if (!Cell_Ready())
    {
      printf("[CLI] cell not ready (%s)\r\n", Cell_StateStr());
      return;
    }
    printf("[CLI] cell pub %s\r\n", cli_bool(Cell_Publish(argv[2])));
    return;
  }

  Cell_Stats(&ok, &err);
  printf("[CLI] cell state=%s ready=%s ok=%lu err=%lu\r\n",
         Cell_StateStr(), cli_bool(Cell_Ready()),
         (unsigned long)ok, (unsigned long)err);
}

static void Cmd_Json(int argc, char **argv)
{
  char buf[JSON_BUF_SMALL];
  const sensor_data_t *d = Sensor_Data();
  char temp[8];
  char hum[8];
  uint16_t n;

  (void)argc;
  (void)argv;

  if (d != NULL)
  {
    (void)snprintf(temp, sizeof(temp), "%.1f", (double)d->temp_c);
    (void)snprintf(hum, sizeof(hum), "%.1f", (double)d->humi_pct);
  }
  else
  {
    (void)snprintf(temp, sizeof(temp), "--");
    (void)snprintf(hum, sizeof(hum), "--");
  }

  n = Json_BuildSensor(temp, hum, Adc_Sensor_Lux(), Adc_Sensor_SmokePpm(),
                       buf, sizeof(buf));
  printf("[CLI] json(%u)=%s\r\n", (unsigned)n, (n != 0U) ? buf : "(build fail)");
}

static void Cmd_SelfTest(int argc, char **argv)
{
  int r;

  /* 不带参数 = 全部跑一遍；带参数只跑一个模块，方便定位 */
  if ((argc >= 2) && (cli_ieq(argv[1], "json") == 1U))
  {
    r = Json_SelfTest();
  }
  else if ((argc >= 2) && (cli_ieq(argv[1], "lora") == 1U))
  {
    r = LoRa_SelfTest();
  }
  else if ((argc >= 2) && (cli_ieq(argv[1], "modbus") == 1U))
  {
    r = Modbus_SelfTest();
  }
  else if ((argc >= 2) && (cli_ieq(argv[1], "adc") == 1U))
  {
    r = Adc_Sensor_SelfTest();
  }
  else if ((argc >= 2) && (cli_ieq(argv[1], "sensor") == 1U))
  {
    r = Sensor_SelfTest();
  }
  else if ((argc >= 2) && (cli_ieq(argv[1], "motor") == 1U))
  {
    r = ServoMotor_SelfTest();
  }
  else if ((argc >= 2) && (cli_ieq(argv[1], "cell") == 1U))
  {
    r = Cell_SelfTest();
  }
  else
  {
    r = Role_SelfTest();
  }

  printf("[CLI] selftest %s (%d)\r\n", (r == 0) ? "PASS" : "FAIL", r);
}

static void Cmd_Fp(int argc, char **argv)
{
  fp_params_t t;
  int32_t id;
  uint8_t ok;

  if (argc == 1)
  {
    FlashParam_Print();
    return;
  }

  if ((argc == 3) && (cli_ieq(argv[1], "set") == 1U))
  {
    id = cli_to_int(argv[2], 65535);
    if ((id < 1) || (id > 65535))
    {
      printf("[CLI] usage: fp set <1-65535>\r\n");
      return;
    }

    t = *FlashParam_Get();
    t.device_id = (uint16_t)id;
    ok = FlashParam_Set(&t);
    printf("[CLI] fp set id=%ld %s\r\n", (long)id, (ok != 0U) ? "ok" : "FAIL");
    return;
  }

  printf("[CLI] usage: fp  |  fp set <1-65535>\r\n");
}

static void Cmd_Rfid(int argc, char **argv)
{
  uint8_t uid[4] = {0};
  uint16_t type = 0U;

  (void)argc;
  (void)argv;

  if (RC522_GetLastCard(uid, &type) == 0U)
  {
    printf("[CLI] rfid no card (v=0x%02X)\r\n", (unsigned)RC522_ReadVersion());
    return;
  }
  printf("[CLI] rfid UID=%02X %02X %02X %02X type=%04X (cached)\r\n",
         (unsigned)uid[0], (unsigned)uid[1],
         (unsigned)uid[2], (unsigned)uid[3], (unsigned)type);
}

static void Cmd_RfidRead(int argc, char **argv)
{
  static const uint8_t key[6] = {0xFFU, 0xFFU, 0xFFU, 0xFFU, 0xFFU, 0xFFU};
  static uint8_t s_rc_inited;
  uint8_t uid[4] = {0U, 0U, 0U, 0U};
  uint8_t buf[16];
  int32_t block = 1;
  uint32_t i;

  if (argc > 2)
  {
    printf("[CLI] usage: rfidread [block 0-63]\r\n");
    return;
  }
  if (argc == 2)
  {
    block = cli_to_int(argv[1], 63);
    if ((block < 0) || (block > 63))
    {
      printf("[CLI] usage: rfidread [block 0-63]\r\n");
      return;
    }
  }

  if (s_rc_inited == 0U)
  {
    s_rc_inited = RC522_Init();
    if (s_rc_inited == 0U)
    {
      printf("[CLI] rc522 init FAIL (spi/power?)\r\n");
      return;
    }
  }

  if (RC522_ReadCardBlock((uint8_t)block, key, uid, buf) == 0U)
  {
    printf("[CLI] rfidread blk%d FAIL (没卡 / 非 M1 卡 / 密钥不是 FFFFFF)\r\n", (int)block);
    return;
  }

  printf("[CLI] rfidread blk%d UID=%02X%02X%02X%02X data=",
         (int)block, uid[0], uid[1], uid[2], uid[3]);
  for (i = 0U; i < 16U; i++)
  {
    printf("%02X ", buf[i]);
  }
  printf("\r\n");
}

static void Cmd_Beep(int argc, char **argv)
{
  (void)argc;
  (void)argv;

  Buzzer_Beep(80U, 60U, 2U);
  printf("[CLI] beep\r\n");
}

static void Cmd_Led(int argc, char **argv)
{
  int32_t n;

  if (argc != 2)
  {
    printf("[CLI] usage: led <1-3>\r\n");
    return;
  }

  n = cli_to_int(argv[1], 3);
  if ((n < 1) || (n > 3))
  {
    printf("[CLI] usage: led <1-3>\r\n");
    return;
  }
  Board_GPIO_Toggle((Board_OUTPUT_ch_t)(n - 1));
  printf("[CLI] led%ld toggled\r\n", (long)n);
}

static void Cmd_Pwm(int argc, char **argv)
{
  int32_t v;

  if (argc == 1)
  {
    printf("[CLI] pwm=%u%% (PA0/TIM2_CH1 1kHz)\r\n", (unsigned)PwmLight_Get());
    return;
  }
  if (argc != 2)
  {
    printf("[CLI] usage: pwm <0-100>\r\n");
    return;
  }

  v = cli_to_int(argv[1], 100);
  if ((v < 0) || (v > 100))
  {
    printf("[CLI] usage: pwm <0-100>\r\n");
    return;
  }
  printf("[CLI] pwm=%u%%\r\n", (unsigned)PwmLight_Set((uint8_t)v));
}

/* ==================== 行缓冲与分发 ==================== */

static void Cli_Exec(char *line)
{
  char *argv[CLI_ARG_MAX];
  char *p = line;
  uint32_t argc = 0U;
  uint32_t i;

  while (*p != '\0')
  {
    while ((*p == ' ') || (*p == '\t'))
    {
      p++;
    }
    if (*p == '\0')
    {
      break;
    }
    if (argc >= CLI_ARG_MAX)
    {
      break;
    }
    argv[argc] = p;
    argc++;
    while ((*p != '\0') && (*p != ' ') && (*p != '\t'))
    {
      p++;
    }
    if (*p != '\0')
    {
      *p = '\0';
      p++;
    }
  }

  if (argc == 0U)
  {
    return;
  }

  for (i = 0U; i < CLI_CMD_COUNT; i++)
  {
    if (cli_ieq(argv[0], s_cmds[i].name) == 1U)
    {
      s_cmds[i].handler((int)argc, argv);
      return;
    }
  }
  printf("[CLI] unknown '%s', try 'help'\r\n", argv[0]);
}

void Cli_Init(void)
{
  s_len = 0U;
  s_overflow = 0U;
  printf("[CLI] ready, %u cmds, type 'help'\r\n",
         (unsigned)CLI_CMD_COUNT);
}

void Cli_Task(void)
{
  uint8_t buf[CLI_READ_CHUNK];
  uint16_t n;
  uint16_t i;
  uint8_t c;

  n = Uart_Available(UART_Debug);
  if (n == 0U)
  {
    return;
  }
  if (n > (uint16_t)sizeof(buf))
  {
    n = (uint16_t)sizeof(buf);
  }
  n = Uart_Read(UART_Debug, buf, n);

  for (i = 0U; i < n; i++)
  {
    c = buf[i];

#if (CLI_ECHO != 0)
    Uart_Write(UART_Debug, &c, 1U);
#endif

    if (c == '\r')
    {
      continue;                     /* CRLF 只认 '\n' */
    }
    if (c == '\n')
    {
      if (s_overflow != 0U)
      {
        s_overflow = 0U;
        s_len = 0U;
        printf("[CLI] line too long (max %u)\r\n", (unsigned)(CLI_LINE_MAX - 1U));
      }
      else if (s_len > 0U)
      {
        s_line[s_len] = '\0';
        Cli_Exec(s_line);
        s_len = 0U;
      }
      continue;
    }

    if (s_len < (uint16_t)(CLI_LINE_MAX - 1U))
    {
      s_line[s_len] = (char)c;
      s_len++;
    }
    else
    {
      s_overflow = 1U;              /* 超长：整行丢弃，等换行时统一报 */
    }
  }
}