#include "cli.h"

#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <ctype.h>

#include "uart_app.h"        /* 收行 + printf 落地到日志口 */
#include "board.h"           /* LED / 计时 */
#include "flash_param.h"     /* 掉电参数 */
#include "rc522.h"           /* 读卡 */
#include "adc_knob.h"        /* 双旋钮 */
#include "buzzer.h"          /* 蜂鸣器 */
#include "lora.h"            /* 收发计数 */
#include "ml307.h"           /* ML307C(4G)：at 透传与状态查询 */
#include "pwm_light.h"       /* PA0 调光 PWM */

#define CLI_ECHO        0U    /* 1 = 把收到的字符原样回显（手打命令时看得见输入） */
#define CLI_ARG_MAX     6U
#define CLI_READ_CHUNK  32U   /* 每次最多吃这么多字节，别让命令把主循环饿住 */

typedef struct
{
  const char *name;                    /* 命令字，小写 */
  void (*handler)(int argc, char **argv);
  const char *help;                    /* help 里显示的一行说明 */
} cli_cmd_t;

/* 命令处理函数（先声明，下面的表要用） */
static void Cmd_Help(int argc, char **argv);
static void Cmd_Stat(int argc, char **argv);
static void Cmd_Fp(int argc, char **argv);
static void Cmd_Rfid(int argc, char **argv);
static void Cmd_Knob(int argc, char **argv);
static void Cmd_Beep(int argc, char **argv);
static void Cmd_Led(int argc, char **argv);
static void Cmd_At(int argc, char **argv);
static void Cmd_Ml307(int argc, char **argv);
static void Cmd_Pwm(int argc, char **argv);
static void Cmd_RfidRead(int argc, char **argv);

/* 加一条命令 = 在表里加一行，分发逻辑不用改 */
static const cli_cmd_t s_cmds[] =
{
  {"help", Cmd_Help, "列出全部命令"},
  {"stat", Cmd_Stat, "打印参数/计数/电压等状态"},
  {"fp",   Cmd_Fp,   "fp 读参数；fp set <id> 改设备号并保存"},
  {"rfid", Cmd_Rfid, "打印当前卡 UID（读轮询缓存，不干扰寻卡）"},
  {"knob", Cmd_Knob, "打印两路旋钮 ADC 原始值与电压"},
  {"beep", Cmd_Beep, "响两声"},
  {"led",  Cmd_Led,  "led <1-3> 翻转对应 LED"},
  {"at",   Cmd_At,   "at <指令> 原样发给 4G 模块，如 at AT+CEREG?"},
  {"ml307", Cmd_Ml307, "查询 4G 状态；ml307 pub 立即发一条上报帧"},
  {"pwm",  Cmd_Pwm,  "pwm 读亮度；pwm <0-100> 设 PA0 调光占空比"},
  {"rfidread", Cmd_RfidRead, "rfidread [块0-63] 认证并读一块（默认 1，KEY=FFFFFF）"},
};

#define CLI_CMD_COUNT  (sizeof(s_cmds) / sizeof(s_cmds[0]))

static char     s_line[CLI_LINE_MAX];
static uint16_t s_len;
static uint8_t  s_overflow;   /* 本行超长：丢弃到换行为止 */

/**
  * 函    数：忽略大小写的命令字比较
  * 参    数：a 输入的命令字；b 表里的命令字
  * 返 回 值：1 = 相同；0 = 不同
  */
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

/**
  * 函    数：把字符串转成 0~上限 的整数，非数字返回 -1
  * 参    数：s 字符串；max 允许的最大值
  * 返 回 值：>=0 解析结果；-1 非法
  */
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

static void Cmd_Help(int argc, char **argv)
{
  uint32_t i;

  (void)argc;
  (void)argv;

  printf("[CLI] commands:\r\n");
  for (i = 0U; i < CLI_CMD_COUNT; i++)
  {
    printf("  %-6s %s\r\n", s_cmds[i].name, s_cmds[i].help);
  }
}

static void Cmd_Stat(int argc, char **argv)
{
  const fp_params_t *p = FlashParam_Get();
  uint32_t i;

  (void)argc;
  (void)argv;

  printf("[CLI] uptime=%lus  rfid v=0x%02X\r\n",
         (unsigned long)(Board_Millis() / 1000U),

         (unsigned)RC522_ReadVersion());
  printf("[CLI] lora tx=%lu rx=%lu\r\n",
         (unsigned long)LoRa_TxCount(),
         (unsigned long)LoRa_RxCount());
  printf("[CLI] fp id=%u period=%ums station=%s\r\n",
         (unsigned)p->device_id, (unsigned)p->report_ms, p->station);
  for (i = 0U; i < ADC_KNOB_NUM; i++)
  {
    printf("[CLI] knob%lu raw=%u mv=%umV\r\n",
           (unsigned long)i,
           (unsigned)Adc_Knob_Raw((uint8_t)i),
           (unsigned)Adc_Knob_MilliVolt((uint8_t)i));
  }
}

static void Cmd_Fp(int argc, char **argv)
{
  fp_params_t t;
  int32_t id;
  uint8_t ok;

  if (argc == 1)
  {
    FlashParam_Print();            /* 与上电那行同一格式，方便对照 */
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

    t = *FlashParam_Get();          /* 拷一份再改，不就地动内部缓存 */
    t.device_id = (uint16_t)id;
    ok = FlashParam_Set(&t);        /* 内部回读逐字节比对，约 20~40ms */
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

  /* 只读 RC522_Task 维护的缓存，不碰芯片 —— 否则会和 300ms 轮询抢卡：
     读走就 HALT，Task 下一轮寻不到卡，会误报 "card removed"。 */
  if (RC522_GetLastCard(uid, &type) == 0U)
  {
    printf("[CLI] rfid no card (v=0x%02X)\r\n", (unsigned)RC522_ReadVersion());
    return;
  }
  printf("[CLI] rfid UID=%02X %02X %02X %02X type=%04X (cached)\r\n",
         (unsigned)uid[0], (unsigned)uid[1],
         (unsigned)uid[2], (unsigned)uid[3], (unsigned)type);
}

static void Cmd_Knob(int argc, char **argv)
{
  uint32_t i;

  (void)argc;
  (void)argv;

  for (i = 0U; i < ADC_KNOB_NUM; i++)
  {
    printf("[CLI] knob%lu raw=%u mv=%umV\r\n",
           (unsigned long)i,
           (unsigned)Adc_Knob_Raw((uint8_t)i),
           (unsigned)Adc_Knob_MilliVolt((uint8_t)i));
  }
}

static void Cmd_Beep(int argc, char **argv)
{
  (void)argc;
  (void)argv;

  Buzzer_Beep(80U, 60U, 2U);        /* 非阻塞：节拍由 Buzzer_Task 推进 */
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

static void Cmd_RfidRead(int argc, char **argv)
{
  static const uint8_t key[6] = {0xFFU, 0xFFU, 0xFFU, 0xFFU, 0xFFU, 0xFFU};
  static uint8_t s_rc_inited;      /* 命令台自带初始化：EN_RFID 只决定是否自动轮询 */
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

/**
  * 函    数：把一行按空格切成参数并分发到命令表
  * 参    数：line 已去掉行尾的完整命令行，会被就地改成多个 '\0' 结尾的片段
  * 返 回 值：无
  */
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
      break;                        /* 参数太多：多的丢掉，不报错 */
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

/**
  * 函    数：初始化命令台（清行缓冲并打欢迎行）
  * 参    数：无
  * 返 回 值：无
  */
void Cli_Init(void)
{
  s_len = 0U;
  s_overflow = 0U;
  printf("[CLI] ready, %u cmds, type 'help'\r\n",
         (unsigned)CLI_CMD_COUNT);
}

/**
  * 函    数：从日志口收字节、拼行、执行（主循环每轮调一次，非阻塞）
  * 参    数：无
  * 返 回 值：无
  * 注    意：一次最多吃 CLI_READ_CHUNK 字节，收不满一行就立刻返回，
  *           不会像 while 等回车那样把 LED 心跳卡住。
  */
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
      continue;                     /* CRLF 只认 '\n'，多余的 '\r' 直接丢 */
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
    if ((c == 0x08U) || (c == 0x7FU))   /* 退格 */
    {
      if (s_len > 0U)
      {
        s_len--;
      }
      continue;
    }
    if (s_len >= (uint16_t)(CLI_LINE_MAX - 1U))
    {
      s_overflow = 1U;              /* 超长：本行作废，等换行再回提示 */
      continue;
    }
    s_line[s_len] = (char)c;
    s_len++;
  }
}

/* ==========================================================================
 * WiFi（ESP8266）：at 透传 / 状态查询
 * ========================================================================== */

/**
  * 说    明：把命令行剩下的部分原样发给 4G 模块。
  *           `at AT+CEREG?` → 模块收到 "AT+CEREG?\r\n"
  *           参数里的空格会被保留（用空格把 argv 重新拼起来），
  *           所以 `at AT+MQTTCFG="clean",1,1` 这种带等号/引号的也能直接用
  *           （引号里不能有空格，CLI 按空格切词）。
  * 注    意：状态机正在等某步响应时透传指令，可能被当成那步的响应；
  *           调试最好等 ml307 显示 READY 再用，或者直接用 USB-TTL 单独调模块。
  */
static void Cmd_At(int argc, char **argv)
{
  char     buf[CLI_LINE_MAX];
  uint16_t n = 0U;
  int      i;

  if (argc < 2)
  {
    printf("[CLI] 用法：at <指令>，例：at AT / at AT+CEREG? / at AT+CSQ\r\n");
    return;
  }

  buf[0] = '\0';
  for (i = 1; i < argc; i++)
  {
    int w = snprintf(buf + n, sizeof(buf) - n, "%s%s",
                     (i > 1) ? " " : "", argv[i]);
    if (w <= 0)
    {
      break;
    }
    n = (uint16_t)(n + (uint16_t)w);
    if (n >= (uint16_t)sizeof(buf))
    {
      n = (uint16_t)(sizeof(buf) - 1U);
      break;
    }
  }

  if (Ml307_SendLine(buf) == 0U)
  {
    printf("[CLI] at 发送失败：串口忙或参数为空\r\n");
    return;
  }
  printf("[CLI] at: %s\r\n", buf);
}

/**
  * 说    明：查 4G 状态；带 pub 参数时立刻补发一条上报 JSON（验收网页出数用）。
  */
static void Cmd_Ml307(int argc, char **argv)
{
  if ((argc >= 2) && (strcmp(argv[1], "pub") == 0))
  {
    if (Ml307_PublishDemo())
    {
      printf("[CLI] ml307: 已排上一条上报\r\n");
    }
    else
    {
      printf("[CLI] ml307: 现在发不了（没 READY 或上一包还没发完），先看 ml307 状态\r\n");
    }
    return;
  }

  Ml307_PrintStat();
}
