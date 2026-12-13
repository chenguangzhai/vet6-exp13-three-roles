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
#include "radiolink.h"       /* 串口槽位调度：切 WiFi/BLE/ZigBee/NB */
#include "json_util.h"       /* JSON 组包 */

/* B 类板载外设：Flash / 网口 / RTC / 屏 / CAN / I2C2 总线 */
#include "w25q16.h"
#include "w5500.h"
#include "i2c2_bus.h"
#include "rx8010.h"
#include "lcd_ili9341.h"
#include "can_tja1050.h"
#include "icm20608.h"        /* 六轴姿态：I2C2 PB10/PB11 */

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
static void Cmd_Flash(int argc, char **argv);
static void Cmd_Eth(int argc, char **argv);
static void Cmd_Rtc(int argc, char **argv);
static void Cmd_Lcd(int argc, char **argv);
static void Cmd_Can(int argc, char **argv);
static void Cmd_I2c(int argc, char **argv);
static void Cmd_Link(int argc, char **argv);
static void Cmd_Imu(int argc, char **argv);

/* B 类外设的探测结果缓存（-1 未探测 / 0 认到） */
static int flash_probe(void);
static int eth_probe(void);
static int rtc_probe(void);
static int lcd_probe(void);
static int can_probe(void);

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
  {"flash",  Cmd_Flash,  "flash info；read <16进制地址> <长度>；write <地址> <16进制字节>；erase <地址>"},
  {"eth",    Cmd_Eth,    "eth info；eth reg <16进制地址> 读通用寄存器"},
  {"rtc",    Cmd_Rtc,    "rtc 读时间；rtc set yy-mm-dd hh:mm:ss 写"},
  {"lcd",    Cmd_Lcd,    "lcd test；lcd clear；lcd rect <x> <y> <w> <h> [色]"},
  {"can",    Cmd_Can,    "can 状态；can send <16进制id> <16进制字节>；can recv"},
  {"i2c",    Cmd_I2c,    "i2c 扫描；i2c read <地址> <寄存器>；i2c write <地址> <寄存器> <值>"},
  {"link",   Cmd_Link,   "link 状态；link select <wifi|ble|lora|zigbee|4g|nb>；link send <模块> <文本>"},
  {"imu",    Cmd_Imu,    "imu 读加速度/角速度；imu raw；imu set <采样周期ms>"},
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
  else if ((argc >= 2) && (cli_ieq(argv[1], "flash") == 1U))
  {
    r = flash_probe();
  }
  else if ((argc >= 2) && (cli_ieq(argv[1], "eth") == 1U))
  {
    r = eth_probe();
  }
  else if ((argc >= 2) && (cli_ieq(argv[1], "rtc") == 1U))
  {
    r = rtc_probe();
  }
  else if ((argc >= 2) && (cli_ieq(argv[1], "lcd") == 1U))
  {
    r = lcd_probe();
  }
  else if ((argc >= 2) && (cli_ieq(argv[1], "can") == 1U))
  {
    r = can_probe();
  }
  else if ((argc >= 2) && (cli_ieq(argv[1], "i2c") == 1U))
  {
    I2C2_Init();
    r = (I2C2_Scan(0, 0U) > 0U) ? 0 : -1;
  }
  else if ((argc >= 2) && (cli_ieq(argv[1], "imu") == 1U))
  {
    r = Icm_SelfTest();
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

/* ==================== B 类板载外设 ==================== */

/* 这几个芯片不一定焊了、也可能坏了：命令第一次用到才探测，结果缓存下来，
   坏片不会每次调用都重走初始化（LCD 初始化本身就有 300 多毫秒延时）。 */
static int8_t s_flash_ok = -1;
static int8_t s_eth_ok   = -1;
static int8_t s_rtc_ok   = -1;
static int8_t s_lcd_ok   = -1;
static int8_t s_can_ok   = -1;

/**
  * 函    数：按 16 进制解析一个数（地址/寄存器号）
  * 参    数：s 字符串；max 允许上限
  * 返 回 值：解析结果，-1 = 非法或超上限
  */
static int32_t cli_to_hex(const char *s, int32_t max)
{
  char *end = NULL;
  unsigned long v;

  if ((s == NULL) || (*s == '\0'))
  {
    return -1;
  }
  if ((s[0] == '0') && ((s[1] == 'x') || (s[1] == 'X')))
  {
    s += 2;
  }
  v = strtoul(s, &end, 16);
  if ((end == NULL) || (*end != '\0') || (v > (unsigned long)max))
  {
    return -1;
  }
  return (int32_t)v;
}

/**
  * 函    数：把连写的 16 进制串拆成字节（"A1B2" -> A1 B2）
  * 参    数：s 字符串；out 输出；max 最多拆几个
  * 返 回 值：拆出的字节数
  */
static uint8_t cli_hex_bytes(const char *s, uint8_t *out, uint8_t max)
{
  uint8_t n = 0U;

  while ((*s != '\0') && (n < max))
  {
    char pair[3];
    char *end = NULL;
    unsigned long v;

    pair[0] = s[0];
    pair[1] = (s[1] != '\0') ? s[1] : '\0';
    pair[2] = '\0';
    v = strtoul(pair, &end, 16);
    if ((end == NULL) || (*end != '\0'))
    {
      break;
    }
    out[n] = (uint8_t)v;
    n++;
    s += (s[1] != '\0') ? 2 : 1;
  }
  return n;
}

/**
  * 函    数：按 16 字节一行打印一段内存
  */
static void cli_hexdump(uint32_t addr, const uint8_t *buf, uint32_t len)
{
  uint32_t i;

  for (i = 0U; i < len; i++)
  {
    if ((i % 16U) == 0U)
    {
      printf("\r\n%06lX: ", (unsigned long)(addr + i));
    }
    printf("%02X ", (unsigned)buf[i]);
  }
  printf("\r\n");
}

static int flash_probe(void)
{
  if (s_flash_ok < 0)
  {
    s_flash_ok = (W25Q16_Init() == 0) ? 0 : -1;
  }
  return (int)s_flash_ok;
}

static int eth_probe(void)
{
  if (s_eth_ok < 0)
  {
    s_eth_ok = (W5500_Init() == 0) ? 0 : -1;
  }
  return (int)s_eth_ok;
}

static int rtc_probe(void)
{
  if (s_rtc_ok < 0)
  {
    I2C2_Init();
    s_rtc_ok = (RX8010_Init() == 0) ? 0 : -1;
  }
  return (int)s_rtc_ok;
}

static int lcd_probe(void)
{
  if (s_lcd_ok < 0)
  {
    LCD_Init();
    s_lcd_ok = 0;
  }
  return (int)s_lcd_ok;
}

static int can_probe(void)
{
  if (s_can_ok < 0)
  {
    s_can_ok = (CAN_Init() == 0) ? 0 : -1;
  }
  return (int)s_can_ok;
}

static void Cmd_Flash(int argc, char **argv)
{
  uint8_t buf[128];
  int32_t addr;
  int32_t len;
  uint8_t n;

  if ((argc >= 2) && (cli_ieq(argv[1], "read") == 1U))
  {
    if (argc != 4)
    {
      printf("[CLI] usage: flash read <16进制地址> <长度 1-128>\r\n");
      return;
    }
    addr = cli_to_hex(argv[2], 0x1FFFFF);
    len  = cli_to_int(argv[3], 128);
    if ((addr < 0) || (len < 1))
    {
      printf("[CLI] bad addr/len\r\n");
      return;
    }
    if (flash_probe() != 0)
    {
      printf("[FLASH] chip not found (JEDEC=%06lX)\r\n", (unsigned long)W25Q16_JedecId());
      return;
    }
    if (W25Q16_Read((uint32_t)addr, buf, (uint32_t)len) != 0)
    {
      printf("[FLASH] read failed\r\n");
      return;
    }
    printf("[FLASH] read %ldB @0x%06lX", (long)len, (unsigned long)addr);
    cli_hexdump((uint32_t)addr, buf, (uint32_t)len);
    return;
  }

  if ((argc >= 4) && (cli_ieq(argv[1], "write") == 1U))
  {
    addr = cli_to_hex(argv[2], 0x1FFFFF);
    if (addr < 0)
    {
      printf("[CLI] usage: flash write <16进制地址> <16进制字节，最多 32>\r\n");
      return;
    }
    n = cli_hex_bytes(argv[3], buf, 32U);
    if (n == 0U)
    {
      printf("[CLI] usage: flash write <16进制地址> <16进制字节，最多 32>\r\n");
      return;
    }
    if (flash_probe() != 0)
    {
      printf("[FLASH] chip not found\r\n");
      return;
    }
    if (W25Q16_WritePage((uint32_t)addr, buf, n) != 0)
    {
      printf("[FLASH] write failed\r\n");
      return;
    }
    printf("[FLASH] wrote %uB @0x%06lX（同扇区须先 erase）\r\n",
           (unsigned)n, (unsigned long)addr);
    return;
  }

  if ((argc == 3) && (cli_ieq(argv[1], "erase") == 1U))
  {
    addr = cli_to_hex(argv[2], 0x1FFFFF);
    if (addr < 0)
    {
      printf("[CLI] usage: flash erase <16进制地址>\r\n");
      return;
    }
    if (flash_probe() != 0)
    {
      printf("[FLASH] chip not found\r\n");
      return;
    }
    if (W25Q16_EraseSector((uint32_t)addr) != 0)
    {
      printf("[FLASH] erase failed\r\n");
      return;
    }
    printf("[FLASH] sector erased @0x%06lX\r\n", (unsigned long)addr);
    return;
  }

  printf("[FLASH] W25Q16 %s JEDEC=%06lX size=2MB\r\n",
         (flash_probe() == 0) ? "OK" : "NOT FOUND",
         (unsigned long)W25Q16_JedecId());
}

static void Cmd_Eth(int argc, char **argv)
{
  int32_t addr;

  if ((argc == 3) && (cli_ieq(argv[1], "reg") == 1U))
  {
    addr = cli_to_hex(argv[2], 0xFFFF);
    if (addr < 0)
    {
      printf("[CLI] usage: eth reg <16进制地址>\r\n");
      return;
    }
    if (eth_probe() != 0)
    {
      printf("[ETH] chip not found\r\n");
      return;
    }
    printf("[ETH] common[0x%04lX]=0x%02X\r\n", (unsigned long)addr,
           (unsigned)W5500_Read8((uint16_t)addr, W5500_BSB_COMMON));
    return;
  }

  if (eth_probe() == 0)
  {
    printf("[ETH] W5500 OK VERSIONR=0x%02X PHYCFGR=0x%02X\r\n",
           (unsigned)W5500_Version(),
           (unsigned)W5500_Read8(0x002Eu, W5500_BSB_COMMON));
  }
  else
  {
    printf("[ETH] W5500 not found (VERSIONR=0x%02X)\r\n", (unsigned)W5500_Version());
  }
}

static void Cmd_Rtc(int argc, char **argv)
{
  RX8010_Time t;
  unsigned y, mo, d, h, mi, s;

  if ((argc >= 2) && (cli_ieq(argv[1], "set") == 1U))
  {
    if (argc != 4)
    {
      printf("[CLI] usage: rtc set yy-mm-dd hh:mm:ss\r\n");
      return;
    }
    if ((sscanf(argv[2], "%u-%u-%u", &y, &mo, &d) != 3) ||
        (sscanf(argv[3], "%u:%u:%u", &h, &mi, &s) != 3))
    {
      printf("[CLI] usage: rtc set yy-mm-dd hh:mm:ss\r\n");
      return;
    }
    if ((y > 99U) || (mo < 1U) || (mo > 12U) || (d < 1U) || (d > 31U) ||
        (h > 23U) || (mi > 59U) || (s > 59U))
    {
      printf("[CLI] bad date/time\r\n");
      return;
    }
    if (rtc_probe() != 0)
    {
      printf("[RTC] RX8010 not found\r\n");
      return;
    }
    t.year = (uint8_t)y;
    t.month = (uint8_t)mo;
    t.day = (uint8_t)d;
    t.weekday = 0U;
    t.hour = (uint8_t)h;
    t.minute = (uint8_t)mi;
    t.second = (uint8_t)s;
    if (RX8010_Write(&t) != 0)
    {
      printf("[RTC] write failed\r\n");
      return;
    }
    printf("[RTC] set 20%02u-%02u-%02u %02u:%02u:%02u\r\n", y, mo, d, h, mi, s);
    return;
  }

  if (rtc_probe() != 0)
  {
    printf("[RTC] RX8010 not found\r\n");
    return;
  }
  if (RX8010_Read(&t) != 0)
  {
    printf("[RTC] read failed\r\n");
    return;
  }
  printf("[RTC] 20%02u-%02u-%02u %02u:%02u:%02u wd=%u\r\n",
         (unsigned)t.year, (unsigned)t.month, (unsigned)t.day,
         (unsigned)t.hour, (unsigned)t.minute, (unsigned)t.second,
         (unsigned)t.weekday);
}

static void Cmd_Lcd(int argc, char **argv)
{
  int32_t x, y, w, h;
  int32_t color = (int32_t)LCD_RED;

  if (lcd_probe() != 0)
  {
    printf("[LCD] init failed\r\n");
    return;
  }

  if ((argc >= 2) && (cli_ieq(argv[1], "test") == 1U))
  {
    LCD_FillRect(0U, 0U, 48U, 48U, LCD_RED);
    LCD_FillRect(56U, 0U, 48U, 48U, LCD_GREEN);
    LCD_FillRect(112U, 0U, 48U, 48U, LCD_BLUE);
    printf("[LCD] 3 color blocks at top-left\r\n");
    return;
  }

  if ((argc >= 2) && (cli_ieq(argv[1], "clear") == 1U))
  {
    LCD_FillRect(0U, 0U, 64U, 64U, LCD_BLACK);
    printf("[LCD] 64x64 black block at (0,0)\r\n");
    return;
  }

  if ((argc >= 6) && (cli_ieq(argv[1], "rect") == 1U))
  {
    x = cli_to_int(argv[2], 239);
    y = cli_to_int(argv[3], 319);
    w = cli_to_int(argv[4], 64);
    h = cli_to_int(argv[5], 64);
    if ((x < 0) || (y < 0) || (w < 1) || (h < 1) ||
        ((x + w) > 240) || ((y + h) > 320))
    {
      printf("[CLI] usage: lcd rect <x 0-239> <y 0-319> <w 1-64> <h 1-64>\r\n");
      return;
    }
    if (argc >= 7)
    {
      int32_t c = cli_to_hex(argv[6], 0xFFFF);
      if (c >= 0)
      {
        color = c;
      }
    }
    LCD_FillRect((uint16_t)x, (uint16_t)y, (uint16_t)w, (uint16_t)h, (uint16_t)color);
    printf("[LCD] rect %ldx%ld at (%ld,%ld) color=0x%04lX\r\n",
           (long)w, (long)h, (long)x, (long)y, (unsigned long)color);
    return;
  }

  printf("[CLI] usage: lcd test | lcd clear | lcd rect <x> <y> <w> <h> [0xRRGGBB565]\r\n");
}

static void Cmd_Can(int argc, char **argv)
{
  uint8_t buf[8];
  uint8_t n;
  uint8_t len;
  uint8_t k;
  uint8_t got;
  uint16_t id;
  int32_t v;

  if (can_probe() != 0)
  {
    printf("[CAN] init failed (PD0/PD1 重映射2)\r\n");
    return;
  }

  if ((argc >= 4) && (cli_ieq(argv[1], "send") == 1U))
  {
    v = cli_to_hex(argv[2], 0x7FF);
    n = cli_hex_bytes(argv[3], buf, 8U);
    if ((v < 0) || (n == 0U))
    {
      printf("[CLI] usage: can send <16进制id 0-7FF> <16进制字节，最多 8>\r\n");
      return;
    }
    if (CAN_SendStd((uint16_t)v, buf, n) != 0)
    {
      printf("[CAN] send failed\r\n");
      return;
    }
    printf("[CAN] sent id=0x%03lX len=%u\r\n", (unsigned long)v, (unsigned)n);
    return;
  }

  if ((argc >= 2) && (cli_ieq(argv[1], "recv") == 1U))
  {
    got = 0U;
    while (got < 4U)
    {
      if (CAN_PollStd(&id, buf, &len) != 1)
      {
        break;
      }
      printf("[CAN] rx id=0x%03X len=%u data=", (unsigned)id, (unsigned)len);
      for (k = 0U; (k < len) && (k < 8U); k++)
      {
        printf("%02X ", (unsigned)buf[k]);
      }
      printf("\r\n");
      got++;
    }
    if (got == 0U)
    {
      printf("[CAN] no frame\r\n");
    }
    return;
  }

  printf("[CAN] TJA1050 500kbps @ PD0/PD1 ready\r\n");
}

static void Cmd_I2c(int argc, char **argv)
{
  uint8_t found[16];
  uint8_t buf[4];
  uint8_t n;
  uint8_t i;
  int32_t addr;
  int32_t reg;
  int32_t val;

  I2C2_Init();

  if ((argc >= 2) && (cli_ieq(argv[1], "read") == 1U))
  {
    if (argc != 4)
    {
      printf("[CLI] usage: i2c read <16进制地址> <16进制寄存器>\r\n");
      return;
    }
    addr = cli_to_hex(argv[2], 0x7F);
    reg  = cli_to_hex(argv[3], 0xFF);
    if ((addr < 0) || (reg < 0))
    {
      printf("[CLI] usage: i2c read <16进制地址> <16进制寄存器>\r\n");
      return;
    }
    if (I2C2_ReadReg((uint8_t)addr, (uint8_t)reg, buf, 1U) != 0)
    {
      printf("[I2C] NAK (addr=0x%02lX)\r\n", (unsigned long)addr);
      return;
    }
    printf("[I2C] 0x%02lX reg0x%02lX = 0x%02X\r\n",
           (unsigned long)addr, (unsigned long)reg, (unsigned)buf[0]);
    return;
  }

  if ((argc >= 2) && (cli_ieq(argv[1], "write") == 1U))
  {
    addr = (argc >= 5) ? cli_to_hex(argv[2], 0x7F) : -1;
    reg  = (argc >= 5) ? cli_to_hex(argv[3], 0xFF) : -1;
    val  = (argc >= 5) ? cli_to_hex(argv[4], 0xFF) : -1;
    if ((addr < 0) || (reg < 0) || (val < 0))
    {
      printf("[CLI] usage: i2c write <16进制地址> <16进制寄存器> <16进制值>\r\n");
      return;
    }
    buf[0] = (uint8_t)val;
    if (I2C2_WriteReg((uint8_t)addr, (uint8_t)reg, buf, 1U) != 0)
    {
      printf("[I2C] NAK (addr=0x%02lX)\r\n", (unsigned long)addr);
      return;
    }
    printf("[I2C] 0x%02lX reg0x%02lX <= 0x%02lX\r\n",
           (unsigned long)addr, (unsigned long)reg, (unsigned long)val);
    return;
  }

  n = I2C2_Scan(found, (uint8_t)sizeof(found));
  printf("[I2C2] %u device(s):", (unsigned)n);
  for (i = 0U; i < n; i++)
  {
    printf(" 0x%02X", (unsigned)found[i]);
  }
  printf("\r\n");
}

/**
  * 函    数：打印一个浮点量（nano 库没有 %f，按三位小数拆成整数打印）
  * 参    数：label 标签；v 数值
  * 返 回 值：无
  */
static void cli_print_f3(const char *label, float v)
{
  int32_t m = (int32_t)(v * 1000.0f);
  int32_t a = (m < 0) ? -m : m;

  printf("%s=%s%ld.%03ld ", label, (m < 0) ? "-" : "",
         (long)(a / 1000), (long)(a % 1000));
}

static void Cmd_Imu(int argc, char **argv)
{
  ICM20608_Data d;

  if ((argc >= 3) && (cli_ieq(argv[1], "set") == 1U))
  {
    int32_t ms = cli_to_int(argv[2], 1000);

    if (ms < 2)
    {
      printf("[CLI] usage: imu set <2-1000>\r\n");
      return;
    }
    Icm_SetSampleMs((uint16_t)ms);
    printf("[IMU] sample=%ldms\r\n", (long)ms);
    return;
  }

  if (!Icm_Ready())
  {
    printf("[IMU] %s %s\r\n", Icm_StateStr(), Icm_Info());
    return;
  }

  if ((argc >= 2) && (cli_ieq(argv[1], "raw") == 1U))
  {
    (void)Icm_SampleNow();
    if (!Icm_Read(&d))
    {
      printf("[IMU] no sample\r\n");
      return;
    }
    printf("[IMU] raw a=%d,%d,%d g=%d,%d,%d t=%d id=0x%02X\r\n",
           (int)d.ax, (int)d.ay, (int)d.az,
           (int)d.gx, (int)d.gy, (int)d.gz, (int)d.temp_raw,
           (unsigned)Icm_WhoAmI());
    return;
  }

  (void)Icm_SampleNow();
  if (!Icm_Read(&d))
  {
    printf("[IMU] no sample\r\n");
    return;
  }
  printf("[IMU] ");
  cli_print_f3("ax", d.ax_g);
  cli_print_f3("ay", d.ay_g);
  cli_print_f3("az", d.az_g);
  printf("\r\n[IMU] ");
  cli_print_f3("gx", d.gx_dps);
  cli_print_f3("gy", d.gy_dps);
  cli_print_f3("gz", d.gz_dps);
  printf("\r\n[IMU] ");
  cli_print_f3("temp", d.temp_c);
  printf("id=0x%02X state=%s\r\n", (unsigned)Icm_WhoAmI(), Icm_StateStr());
}

static void Cmd_Link(int argc, char **argv)
{
  rl_mod_t m = RL_MOD_NONE;

  if ((argc >= 3) && (cli_ieq(argv[1], "select") == 1U))
  {
    if (RadioLink_ParseMod(argv[2], &m) == false)
    {
      printf("[CLI] usage: link select <wifi|ble|lora|zigbee|4g|nb>\r\n");
      return;
    }
    printf("[LINK] select %s -> %s\r\n", RadioLink_ModName(m),
           cli_bool(RadioLink_Select(m)));
    return;
  }

  if ((argc >= 4) && (cli_ieq(argv[1], "send") == 1U))
  {
    if (RadioLink_ParseMod(argv[2], &m) == false)
    {
      printf("[CLI] usage: link send <wifi|ble|lora|zigbee|4g|nb> <文本>\r\n");
      return;
    }
    printf("[LINK] send %s -> %s\r\n", RadioLink_ModName(m),
           cli_bool(RadioLink_Send(m, (const uint8_t *)argv[3],
                                   (uint16_t)strlen(argv[3]))));
    return;
  }

  if ((argc >= 2) && (cli_ieq(argv[1], "selftest") == 1U))
  {
    int r = RadioLink_SelfTest();

    printf("[LINK] selftest %s (%d)\r\n", (r == 0) ? "PASS" : "FAIL", r);
    return;
  }

  RadioLink_Status();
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
