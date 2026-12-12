/**
  * RC522 驱动实现（MFRC522 + 软件 SPI）
  *
  * 移植来源：`参考/STM32基础实验例程/实验11-RFID读取数据实验/HARDWARE/RC522/rc522.c`
  * 保留了它的寄存器时序与寻卡流程（那部分是纯协议，与引脚无关），改掉了四处：
  *   1. 引脚：由 PA0/PC0/PC1/PC2/PC3 改为任务的 PC0/PC1/PB10/PB11/PC2
  *   2. 延时：delay_us/delay_ms -> Board 层的 Delay_Us/Delay_Ms、Board_Millis
  *   3. 删掉例程里 LCD/BEEP/USART 直调和 GPIOF->BSRR 那套另一版硬件的宏
  *   4. 复位等待加超时：原例程是 `while (ReadRawRC(CommandReg) & 0x10);`，
  *      一旦 SPI 不通会死循环、开机就卡死在这里。这里改成超时返回失败。
  */
#include "rc522.h"
#include "board.h"
#include <stdio.h>
#include <string.h>

/* 引脚宏由 CubeMX 生成代码提供。没生成就来编译，直接给出人话提示，
   而不是让编译器报一堆 "undeclared identifier" 让人猜。 */
#if !defined(RC522_CS_Pin) || !defined(RC522_CS_GPIO_Port) || \
    !defined(RC522_SCK_Pin) || !defined(RC522_MOSI_Pin) ||       \
    !defined(RC522_MISO_Pin) || !defined(RC522_RST_Pin)
#error "缺少 RC522 引脚宏：请在 CubeMX 里针对 ZET6_Project.ioc 执行 Generate Code"
#endif

#if RC522_LOG_EN
#define RC522_LOG(...)   printf(__VA_ARGS__)
#else
#define RC522_LOG(...)   do { } while (0)
#endif

/* 复位等待上限（毫秒）。正常 1ms 内就绪，50ms 还没好说明芯片没通 */
#define RC522_RESET_TIMEOUT_MS   50U
/* 收发等待的轮询次数上限。软 SPI 下一次寄存器访问约 100us，
   1000 次 ≈ 100ms，比卡片 25ms 的应答窗口宽松，又不会真的卡住 */
#define RC522_XFER_RETRY         1000U

/* ---------------- 引脚电平操作 ----------------
   RC522 的 CS 是低有效：拉低 = 选中，拉高 = 释放。
   注意：CS 必须由软件控制，不能像 LCD 那样直接接地——
   因为同一组线上只有它一个从设备时虽然也能工作，
   但 MFRC522 的复位与 FIFO 操作依赖 CS 的上升沿结束事务。 */
static void rc522_cs(uint8_t low)
{
  HAL_GPIO_WritePin(RC522_CS_GPIO_Port, RC522_CS_Pin,
                    (low != 0U) ? GPIO_PIN_RESET : GPIO_PIN_SET);
}

static void rc522_sck(uint8_t high)
{
  HAL_GPIO_WritePin(RC522_SCK_GPIO_Port, RC522_SCK_Pin,
                    (high != 0U) ? GPIO_PIN_SET : GPIO_PIN_RESET);
}

static void rc522_mosi(uint8_t high)
{
  HAL_GPIO_WritePin(RC522_MOSI_GPIO_Port, RC522_MOSI_Pin,
                    (high != 0U) ? GPIO_PIN_SET : GPIO_PIN_RESET);
}

static void rc522_rst(uint8_t high)
{
  HAL_GPIO_WritePin(RC522_RST_GPIO_Port, RC522_RST_Pin,
                    (high != 0U) ? GPIO_PIN_SET : GPIO_PIN_RESET);
}

static uint8_t rc522_miso(void)
{
  return (HAL_GPIO_ReadPin(RC522_MISO_GPIO_Port, RC522_MISO_Pin) == GPIO_PIN_SET) ? 1U : 0U;
}

/* ---------------- 软件 SPI 单字节收发 ----------------
   MFRC522 只支持 SPI 模式 0：SCK 空闲低、上升沿采样、MSB 先出。
   时序照抄原例程（它已在实机跑通过），只把延时换成 Delay_Us。 */

static void rc522_spi_send(uint8_t byte)
{
  uint8_t i;

  for (i = 0U; i < 8U; i++)
  {
    rc522_mosi((byte & 0x80U) != 0U ? 1U : 0U);
    Delay_Us(RC522_SPI_DELAY_US);

    rc522_sck(0U);
    Delay_Us(RC522_SPI_DELAY_US);

    rc522_sck(1U);
    Delay_Us(RC522_SPI_DELAY_US);

    byte = (uint8_t)(byte << 1);
  }
}

static uint8_t rc522_spi_read(void)
{
  uint8_t i;
  uint8_t data = 0U;

  for (i = 0U; i < 8U; i++)
  {
    data = (uint8_t)(data << 1);

    rc522_sck(0U);
    Delay_Us(RC522_SPI_DELAY_US);

    if (rc522_miso() != 0U)
    {
      data |= 0x01U;
    }
    Delay_Us(RC522_SPI_DELAY_US);

    rc522_sck(1U);
    Delay_Us(RC522_SPI_DELAY_US);
  }

  return data;
}

/* ---------------- 寄存器读写 ----------------
   地址字节格式：bit7 = 1 表示读、0 表示写；bit1..6 = 寄存器地址；bit0 固定 0。 */
static uint8_t ReadRawRC(uint8_t addr)
{
  uint8_t value;

  rc522_cs(1U);
  rc522_spi_send((uint8_t)(((addr << 1) & 0x7EU) | 0x80U));
  value = rc522_spi_read();
  rc522_cs(0U);

  return value;
}

static void WriteRawRC(uint8_t addr, uint8_t value)
{
  rc522_cs(1U);
  rc522_spi_send((uint8_t)((addr << 1) & 0x7EU));
  rc522_spi_send(value);
  rc522_cs(0U);
}

static void SetBitMask(uint8_t addr, uint8_t mask)
{
  uint8_t value = ReadRawRC(addr);
  WriteRawRC(addr, (uint8_t)(value | mask));
}

static void ClearBitMask(uint8_t addr, uint8_t mask)
{
  uint8_t value = ReadRawRC(addr);
  WriteRawRC(addr, (uint8_t)(value & (uint8_t)(~mask)));
}

/* ---------------- 天线 ----------------
   不开天线，芯片一切正常但永远读不到卡——"能读版本号、读不到卡"时先查这里。 */
static void PcdAntennaOn(void)
{
  uint8_t value = ReadRawRC(RC522_REG_TX_CONTROL);

  if ((value & 0x03U) == 0U)
  {
    SetBitMask(RC522_REG_TX_CONTROL, 0x03U);
  }
}

/* ---------------- 复位 ----------------
   返回 1 = 复位完成，0 = 超时（芯片没应答）。 */
static uint8_t PcdReset(void)
{
  uint32_t t0;

  rc522_rst(1U);
  Delay_Us(1U);
  rc522_rst(0U);      /* RST 低有效：拉低产生复位脉冲 */
  Delay_Us(1U);
  rc522_rst(1U);
  Delay_Us(1U);

  WriteRawRC(RC522_REG_COMMAND, RC522_CMD_RESETPHASE);

  t0 = Board_Millis();
  while ((ReadRawRC(RC522_REG_COMMAND) & 0x10U) != 0U)
  {
    if ((uint32_t)(Board_Millis() - t0) >= RC522_RESET_TIMEOUT_MS)
    {
      return 0U;      /* 原例程在这里会死循环，一旦接线错就开机卡死 */
    }
  }

  Delay_Us(1U);
  WriteRawRC(RC522_REG_MODE, 0x3DU);
  WriteRawRC(RC522_REG_T_RELOAD_L, 30U);
  WriteRawRC(RC522_REG_T_RELOAD_H, 0U);
  WriteRawRC(RC522_REG_T_MODE, 0x8DU);
  WriteRawRC(RC522_REG_T_PRESCALER, 0x3EU);
  WriteRawRC(RC522_REG_TX_AUTO, 0x40U);

  return 1U;
}

/* ---------------- 配成 ISO14443-A 工作模式 ---------------- */
static void PcdConfigIsoA(void)
{
  ClearBitMask(RC522_REG_STATUS2, 0x08U);
  WriteRawRC(RC522_REG_MODE, 0x3DU);
  WriteRawRC(RC522_REG_RX_SEL, 0x86U);
  WriteRawRC(RC522_REG_RF_CFG, 0x7FU);       /* 接收增益拉满，读卡距离最远 */
  WriteRawRC(RC522_REG_T_RELOAD_L, 30U);
  WriteRawRC(RC522_REG_T_RELOAD_H, 0U);
  WriteRawRC(RC522_REG_T_MODE, 0x8DU);
  WriteRawRC(RC522_REG_T_PRESCALER, 0x3EU);
  Delay_Us(2U);

  PcdAntennaOn();
}

/* ---------------- 与卡片通信（收发一帧） ---------------- */
static uint8_t PcdComMF522(uint8_t command, uint8_t *in, uint8_t in_len,
                           uint8_t *out, uint32_t *out_bits)
{
  uint8_t status = RC522_ERR;
  uint8_t irq_en = 0U;
  uint8_t wait_for = 0U;
  uint8_t irq_now;
  uint8_t n;
  uint8_t last_bits;
  uint32_t i;
  uint32_t retry;

  switch (command)
  {
    case RC522_CMD_AUTHENT:
      irq_en = 0x12U;
      wait_for = 0x10U;
      break;

    case RC522_CMD_TRANSCEIVE:
      irq_en = 0x77U;
      wait_for = 0x30U;
      break;

    default:
      break;
  }

  WriteRawRC(RC522_REG_COM_IEN, (uint8_t)(irq_en | 0x80U));
  ClearBitMask(RC522_REG_COM_IRQ, 0x80U);
  WriteRawRC(RC522_REG_COMMAND, RC522_CMD_IDLE);
  SetBitMask(RC522_REG_FIFO_LEVEL, 0x80U);   /* 清空 FIFO */

  for (i = 0U; i < in_len; i++)
  {
    WriteRawRC(RC522_REG_FIFO_DATA, in[i]);
  }

  WriteRawRC(RC522_REG_COMMAND, command);

  if (command == RC522_CMD_TRANSCEIVE)
  {
    SetBitMask(RC522_REG_BIT_FRAMING, 0x80U); /* 置 StartSend，启动发送 */
  }

  retry = RC522_XFER_RETRY;
  do
  {
    irq_now = ReadRawRC(RC522_REG_COM_IRQ);
    retry--;
  } while ((retry != 0U) && ((irq_now & 0x01U) == 0U) && ((irq_now & wait_for) == 0U));

  ClearBitMask(RC522_REG_BIT_FRAMING, 0x80U);

  if (retry != 0U)
  {
    /* 错误寄存器：BufferOvfl / CollErr / ParityErr / ProtocolErr 任一置位都算失败 */
    if ((ReadRawRC(RC522_REG_ERROR) & 0x1BU) == 0U)
    {
      status = RC522_OK;

      if ((irq_now & irq_en & 0x01U) != 0U)
      {
        status = RC522_NOTAGERR;     /* 定时器到点：天线区里没卡 */
      }

      if (command == RC522_CMD_TRANSCEIVE)
      {
        n = ReadRawRC(RC522_REG_FIFO_LEVEL);
        last_bits = (uint8_t)(ReadRawRC(RC522_REG_CONTROL) & 0x07U);

        if (last_bits != 0U)
        {
          *out_bits = ((uint32_t)n - 1U) * 8U + last_bits;
        }
        else
        {
          *out_bits = (uint32_t)n * 8U;
        }

        if (n == 0U)
        {
          n = 1U;
        }
        if (n > RC522_FIFO_LEN)
        {
          n = RC522_FIFO_LEN;
        }

        for (i = 0U; i < n; i++)
        {
          out[i] = ReadRawRC(RC522_REG_FIFO_DATA);
        }
      }
    }
    else
    {
      status = RC522_ERR;
    }
  }

  SetBitMask(RC522_REG_CONTROL, 0x80U);      /* 停内部定时器 */
  WriteRawRC(RC522_REG_COMMAND, RC522_CMD_IDLE);

  return status;
}

/* ---------------- 寻卡 ---------------- */
static uint8_t PcdRequest(uint8_t req_code, uint8_t *tag_type)
{
  uint8_t status;
  uint8_t buf[RC522_FIFO_LEN];
  uint32_t bits = 0U;

  ClearBitMask(RC522_REG_STATUS2, 0x08U);
  WriteRawRC(RC522_REG_BIT_FRAMING, 0x07U);  /* 最后一位只发 7 个 bit */
  SetBitMask(RC522_REG_TX_CONTROL, 0x03U);   /* 开载波 */

  buf[0] = req_code;

  status = PcdComMF522(RC522_CMD_TRANSCEIVE, buf, 1U, buf, &bits);

  if ((status == RC522_OK) && (bits == 0x10U))
  {
    tag_type[0] = buf[0];
    tag_type[1] = buf[1];
  }
  else
  {
    status = RC522_ERR;
  }

  return status;
}

/* ---------------- 防冲突，读出 4 字节 UID ---------------- */
static uint8_t PcdAnticoll(uint8_t *uid)
{
  uint8_t status;
  uint8_t i;
  uint8_t bcc = 0U;
  uint8_t buf[RC522_FIFO_LEN];
  uint32_t bits = 0U;

  ClearBitMask(RC522_REG_STATUS2, 0x08U);
  WriteRawRC(RC522_REG_BIT_FRAMING, 0x00U);
  ClearBitMask(RC522_REG_COLL, 0x80U);

  buf[0] = 0x93U;    /* PICC_ANTICOLL1 */
  buf[1] = 0x20U;

  status = PcdComMF522(RC522_CMD_TRANSCEIVE, buf, 2U, buf, &bits);

  if (status == RC522_OK)
  {
    for (i = 0U; i < 4U; i++)
    {
      uid[i] = buf[i];
      bcc ^= buf[i];
    }

    if (bcc != buf[4])     /* 第 5 字节是校验和，对不上说明数据被干扰 */
    {
      status = RC522_ERR;
    }
  }

  SetBitMask(RC522_REG_COLL, 0x80U);

  return status;
}

/* ---------------- 用芯片算 CRC16 ---------------- */
static void CalulateCRC(uint8_t *in, uint8_t len, uint8_t *out)
{
  uint8_t i;
  uint8_t n;

  ClearBitMask(RC522_REG_DIV_IRQ, 0x04U);
  WriteRawRC(RC522_REG_COMMAND, RC522_CMD_IDLE);
  SetBitMask(RC522_REG_FIFO_LEVEL, 0x80U);

  for (i = 0U; i < len; i++)
  {
    WriteRawRC(RC522_REG_FIFO_DATA, in[i]);
  }

  WriteRawRC(RC522_REG_COMMAND, RC522_CMD_CALCCRC);

  n = 0xFFU;
  do
  {
    i = ReadRawRC(RC522_REG_DIV_IRQ);
    n--;
  } while ((n != 0U) && ((i & 0x04U) == 0U));

  out[0] = ReadRawRC(RC522_REG_CRC_RESULT_L);
  out[1] = ReadRawRC(RC522_REG_CRC_RESULT_M);
}

/* ---------------- 让卡休眠（HALT） ----------------
   为什么必须发：ISO14443A 的卡被"选卡"后进入 ACTIVE 态，此后不再应答寻卡命令。
   不 HALT 的话，下一次寻卡必然失败 → 程序报 card removed；而卡其实还在场里，
   过一会儿又能被激活 → 于是出现"读到 -> removed -> 再读到"的交替（实机就是这个现象）。
   HALT 之后卡退回 HALT 态，下一次 REQALL(0x52) 就是"唤醒"命令，能一直读到。

   实现说明：HALT 卡不回任何数据，若用收发模式等应答，必然白等到 25ms 超时。
   所以这里只发不等：启动发送后给 1ms（4 字节 @106kbps 只要约 0.4ms），
   然后收尾。省下来的 24ms 让主循环能继续采样旋钮。 */
static void PcdHalt(void)
{
  uint8_t buf[4];
  uint8_t i;

  buf[0] = 0x50U;      /* PICC_HALT */
  buf[1] = 0x00U;
  CalulateCRC(buf, 2U, &buf[2]);

  ClearBitMask(RC522_REG_STATUS2, 0x08U);
  WriteRawRC(RC522_REG_COMMAND, RC522_CMD_IDLE);
  SetBitMask(RC522_REG_FIFO_LEVEL, 0x80U);

  for (i = 0U; i < 4U; i++)
  {
    WriteRawRC(RC522_REG_FIFO_DATA, buf[i]);
  }

  WriteRawRC(RC522_REG_COMMAND, RC522_CMD_TRANSCEIVE);
  SetBitMask(RC522_REG_BIT_FRAMING, 0x80U);   /* 启动发送 */

  Delay_Ms(1U);                               /* 等它把 4 个字发送完 */

  ClearBitMask(RC522_REG_BIT_FRAMING, 0x80U);
  WriteRawRC(RC522_REG_COMMAND, RC522_CMD_IDLE);
}

/* ---------------- 选卡 ---------------- */
static uint8_t PcdSelect(uint8_t *uid)
{
  uint8_t status;
  uint8_t i;
  uint8_t buf[RC522_FIFO_LEN];
  uint32_t bits = 0U;

  buf[0] = 0x93U;    /* PICC_ANTICOLL1 */
  buf[1] = 0x70U;
  buf[6] = 0U;

  for (i = 0U; i < 4U; i++)
  {
    buf[i + 2U] = uid[i];
    buf[6] ^= uid[i];
  }

  CalulateCRC(buf, 7U, &buf[7]);

  ClearBitMask(RC522_REG_STATUS2, 0x08U);

  status = PcdComMF522(RC522_CMD_TRANSCEIVE, buf, 9U, buf, &bits);

  if ((status == RC522_OK) && (bits == 0x18U))
  {
    return RC522_OK;
  }

  return RC522_ERR;
}

/* ---------------- 对外接口 ---------------- */

uint8_t RC522_ReadVersion(void)
{
  return ReadRawRC(RC522_REG_VERSION);
}

uint8_t RC522_Init(void)
{
  uint8_t version;

  /* 先让总线进空闲态：CS 高、SCK 低、MOSI 低、RST 高。
     这里只写电平，模式与上下拉已由 MX_GPIO_Init() 配好。 */
  rc522_cs(0U);
  rc522_sck(0U);
  rc522_mosi(0U);
  rc522_rst(1U);

  Delay_Ms(5U);    /* 模块上电稳定时间 */

  if (PcdReset() == 0U)
  {
    RC522_LOG("[RFID] reset timeout (spi/power?) v=0x%02X\r\n", ReadRawRC(RC522_REG_VERSION));
    return 0U;
  }

  PcdConfigIsoA();

  version = ReadRawRC(RC522_REG_VERSION);

  /* 0x00 / 0xFF 是典型的"总线没通"（MISO 被上拉或被拉低）。
     其余值（常见 0x91/0x92，个别兼容片 0x88/0x12）都认为芯片在线。 */
  if ((version == 0x00U) || (version == 0xFFU))
  {
    RC522_LOG("[RFID] no chip, version=0x%02X\r\n", version);
    return 0U;
  }

  RC522_LOG("[RFID] rc522 ready, version=0x%02X\r\n", version);
  return 1U;
}

uint8_t RC522_ReadUid(uint8_t uid[4], uint16_t *tag_type)
{
  uint8_t type[2];

  if (PcdRequest(RC522_PICC_REQALL, type) != RC522_OK)
  {
    return 0U;      /* 天线区没卡：这是常态，不算错误 */
  }

  if (tag_type != NULL)
  {
    *tag_type = (uint16_t)(((uint16_t)type[0] << 8) | (uint16_t)type[1]);
  }

  if (PcdAnticoll(uid) != RC522_OK)
  {
    return 0U;
  }

  if (PcdSelect(uid) != RC522_OK)
  {
    return 0U;
  }

  /* 选卡成功后立刻让卡休眠，否则下一轮寻不到（详见 PcdHalt 的注释） */
  PcdHalt();

  return 1U;
}

/* ---------------- 认证 / 读块 / 写块 ----------------
   对齐例程：14-RFID读取实验/RC522/HARDWARE/rc522.c
     PcdAuthState 966-1002 行、PcdWrite 1004-1045 行、PcdRead 1047-1077 行
   这三段是纯 ISO14443A 协议，与引脚无关，原样搬过来，只把状态值换成本文件的
   RC522_OK / RC522_ERR、缓冲长度换成本文件的宏。
   例程 RC522_Read() 的调用顺序：寻卡 -> 防冲突 -> 选卡 -> 认证 -> 读块。
   ⚠ 本文件的 RC522_ReadUid() 在选卡后立刻 PcdHalt()，卡片会回到 HALT 态，
     所以「RC522_ReadUid() 之后直接 RC522_AuthSector()」必然失败，
     必须重新走一遍 寻卡 -> 防冲突 -> 选卡（详见 rc522.h 三个接口的注释）。 */

/**
  * 函    数：验证 M1 卡指定块的 KEY A 密码（对齐例程 rc522.c:966-1002）
  * 参    数：block 块地址；key 6 字节密钥；uid 卡片 UID（认证帧只用前 4 字节）
  * 返 回 值：RC522_OK / RC522_ERR
  */
uint8_t RC522_AuthSector(uint8_t block, const uint8_t key[6], const uint8_t uid[4])
{
  uint8_t frame[12];
  uint8_t i;
  uint8_t status;
  uint32_t bits = 0U;

  frame[0] = RC522_PICC_AUTH_A;      /* 0x60 = 验证 KEY A */
  frame[1] = block;

  for (i = 0U; i < 6U; i++)
  {
    frame[2U + i] = key[i];
  }

  /* 认证帧的卡号部分实际只有 4 字节。例程源码往 buf[8..13] 拷了 6 字节，
     但送缓冲长度是 12，末尾 2 字节根本没写进 FIFO 发出去（而且它从 SN[4]
     越界读）。这里只拷 4 字节，和真正发上总线的帧完全一致。 */
  for (i = 0U; i < 4U; i++)
  {
    frame[8U + i] = uid[i];
  }

  status = PcdComMF522(RC522_CMD_AUTHENT, frame, 12U, frame, &bits);

  /* 例程判定：收发成功 且 Status2Reg 的 bit3（MFCrypto1On）置位，才算认证通过 */
  if ((status != RC522_OK) || ((ReadRawRC(RC522_REG_STATUS2) & 0x08U) == 0U))
  {
    return RC522_ERR;
  }

  return RC522_OK;
}

/**
  * 函    数：读 M1 卡一块 16 字节（对齐例程 rc522.c:1047-1077）
  * 参    数：block 块地址；buf 输出 16 字节
  * 返 回 值：RC522_OK / RC522_ERR
  */
uint8_t RC522_ReadBlock(uint8_t block, uint8_t buf[16])
{
  uint8_t frame[RC522_FIFO_LEN];
  uint8_t status;
  uint32_t bits = 0U;

  frame[0] = RC522_PICC_READ;        /* 0x30 = 读块 */
  frame[1] = block;
  CalulateCRC(frame, 2U, &frame[2]);

  status = PcdComMF522(RC522_CMD_TRANSCEIVE, frame, 4U, frame, &bits);

  /* 例程的成功条件：返回 0x90 bit = 144 bit = 16 字节数据 + 2 字节 CRC。
     例程不校验 CRC 内容，这里也不校验，保持行为一致。 */
  if ((status != RC522_OK) || (bits != 0x90U))
  {
    return RC522_ERR;
  }

  memcpy(buf, frame, 16U);

  return RC522_OK;
}

/**
  * 函    数：写 M1 卡一块 16 字节（对齐例程 rc522.c:1004-1045）
  * 参    数：block 块地址；buf 要写的 16 字节
  * 返 回 值：RC522_OK / RC522_ERR
  */
uint8_t RC522_WriteBlock(uint8_t block, const uint8_t buf[16])
{
  uint8_t frame[18];                 /* 16 字节数据 + 2 字节 CRC（例程 MAXRLEN = 18） */
  uint8_t status;
  uint32_t bits = 0U;

  frame[0] = RC522_PICC_WRITE;       /* 0xA0 = 写块 */
  frame[1] = block;
  CalulateCRC(frame, 2U, &frame[2]);

  /* 第一步：发写命令，卡用 4 bit 应答 ACK（低 4 位 = 0x0A） */
  status = PcdComMF522(RC522_CMD_TRANSCEIVE, frame, 4U, frame, &bits);

  if ((status != RC522_OK) || (bits != 4U) || ((frame[0] & 0x0FU) != 0x0AU))
  {
    return RC522_ERR;
  }

  /* 第二步：发 16 字节数据 + CRC，卡再回一次 4 bit ACK */
  memcpy(frame, buf, 16U);
  CalulateCRC(frame, 16U, &frame[16]);

  status = PcdComMF522(RC522_CMD_TRANSCEIVE, frame, 18U, frame, &bits);

  if ((status != RC522_OK) || (bits != 4U) || ((frame[0] & 0x0FU) != 0x0AU))
  {
    return RC522_ERR;
  }

  return RC522_OK;
}

/**
  * 函    数：一枪到底：寻卡 -> 防冲突 -> 选卡 -> 认证 -> 读块 -> 休眠
  * 参    数：block 块地址；key 6 字节密钥；uid 输出卡号(可为 0)；buf 输出 16 字节(可为 0)
  * 返 回 值：1 = 成功读到；0 = 没卡 / 认证失败 / 读失败
  * 说    明：例程 14 的 RC522_Read() 就是这个顺序（rc522.c:1140 起）。
  *           RC522_ReadUid() 选卡后会 PcdHalt，所以想读块不能再走它，
  *           必须用这个函数重新从寻卡开始，否则认证一定失败。
  */
uint8_t RC522_ReadCardBlock(uint8_t block, const uint8_t key[6],
                            uint8_t uid[4], uint8_t buf[16])
{
  uint8_t type[2];
  uint8_t local_uid[4];
  uint8_t local_buf[16];
  uint8_t *p_uid = (uid != 0) ? uid : local_uid;
  uint8_t *p_buf = (buf != 0) ? buf : local_buf;

  if (PcdRequest(RC522_PICC_REQALL, type) != RC522_OK)
  {
    return 0U;      /* 天线区没卡：常态 */
  }

  if (PcdAnticoll(p_uid) != RC522_OK)
  {
    return 0U;
  }

  if (PcdSelect(p_uid) != RC522_OK)
  {
    return 0U;
  }

  if (RC522_AuthSector(block, key, p_uid) != RC522_OK)
  {
    PcdHalt();
    return 0U;
  }

  if (RC522_ReadBlock(block, p_buf) != RC522_OK)
  {
    PcdHalt();
    return 0U;
  }

  PcdHalt();
  return 1U;
}

/* ---------------- 最近一次读到的卡（外面只读，不碰芯片） ----------------
   放文件级是为了让 CLI 能查询：`rfid` 命令以前直接操作芯片，会和 RC522_Task
   抢同一颗卡片（读走就 HALT，Task 下一轮误判"卡被拿走"），现在改成只读这里。 */
static uint8_t  s_has_card;
static uint8_t  s_last_uid[4];
static uint16_t s_last_type;

/**
  * 函    数：查询最近一次读到的卡（不访问芯片，不改变卡片状态）
  * 参    数：uid 输出 4 字节卡号，可传 0；tag_type 输出类型，可传 0
  * 返 回 值：1 = 卡仍在场；0 = 当前没有卡
  */
uint8_t RC522_GetLastCard(uint8_t uid[4], uint16_t *tag_type)
{
  if (s_has_card == 0U)
  {
    return 0U;
  }
  if (uid != 0)
  {
    memcpy(uid, s_last_uid, 4U);
  }
  if (tag_type != 0)
  {
    *tag_type = s_last_type;
  }
  return 1U;
}

void RC522_Task(void)
{
  static uint32_t t_poll;

  uint8_t  uid[4] = {0U, 0U, 0U, 0U};
  uint16_t type = 0U;

  if (!Timer_Expired(&t_poll, RC522_POLL_MS))
  {
    return;
  }

  if (RC522_ReadUid(uid, &type))
  {
    uint8_t changed = (uint8_t)((s_has_card == 0U) || (memcmp(uid, s_last_uid, 4U) != 0));

    if (changed != 0U)
    {
      RC522_LOG("[RFID] UID=%02X %02X %02X %02X type=%04X\r\n",
                uid[0], uid[1], uid[2], uid[3], (unsigned)type);
      memcpy(s_last_uid, uid, 4U);
      s_last_type = type;
      s_has_card = 1U;
    }
  }
  else if (s_has_card != 0U)
  {
    /* 只在"卡被拿走"这一次打印，避免没卡时每 300ms 刷一行噪音 */
    RC522_LOG("[RFID] card removed\r\n");
    s_has_card = 0U;
  }
}
