/**
 * @file    w25q16.c
 * @brief   W25Q16JV 软件 SPI 驱动（PB12~PB15）
 */
#include "w25q16.h"
#include "main.h"
#include "board.h"

/* PB12=CS, PB13=CLK, PB14=MOSI, PB15=MISO（VET6 板载 W25Q16，未进 .ioc） */
#define W25_CS_PORT    GPIOB
#define W25_CS_PIN     GPIO_PIN_12
#define W25_CLK_PORT   GPIOB
#define W25_CLK_PIN    GPIO_PIN_13
#define W25_MOSI_PORT  GPIOB
#define W25_MOSI_PIN   GPIO_PIN_14
#define W25_MISO_PORT  GPIOB
#define W25_MISO_PIN   GPIO_PIN_15

#define W25_CS_LOW()   HAL_GPIO_WritePin(W25_CS_PORT,   W25_CS_PIN,   GPIO_PIN_RESET)
#define W25_CS_HIGH()  HAL_GPIO_WritePin(W25_CS_PORT,   W25_CS_PIN,   GPIO_PIN_SET)
#define W25_CLK_LOW()  HAL_GPIO_WritePin(W25_CLK_PORT,  W25_CLK_PIN,  GPIO_PIN_RESET)
#define W25_CLK_HIGH() HAL_GPIO_WritePin(W25_CLK_PORT,  W25_CLK_PIN,  GPIO_PIN_SET)
#define W25_MOSI(v)    HAL_GPIO_WritePin(W25_MOSI_PORT, W25_MOSI_PIN, (v) ? GPIO_PIN_SET : GPIO_PIN_RESET)
#define W25_MISO()     HAL_GPIO_ReadPin(W25_MISO_PORT,  W25_MISO_PIN)

#define W25_CMD_WRITE_ENABLE 0x06u
#define W25_CMD_READ_STATUS1 0x05u
#define W25_CMD_READ_DATA    0x03u
#define W25_CMD_PAGE_PROGRAM 0x02u
#define W25_CMD_SECTOR_ERASE 0x20u
#define W25_CMD_CHIP_ERASE   0xC7u
#define W25_CMD_JEDEC_ID     0x9Fu

static uint32_t s_jedec;

static uint8_t spi_xfer(uint8_t out)
{
    uint8_t in = 0;
    for (uint8_t i = 0; i < 8; i++)
    {
        W25_MOSI(out & 0x80u);
        out <<= 1;
        W25_CLK_HIGH();
        Delay_Us(1);
        in = (uint8_t)((in << 1) | (W25_MISO() == GPIO_PIN_SET ? 1u : 0u));
        W25_CLK_LOW();
        Delay_Us(1);
    }
    return in;
}

static void send_cmd(uint8_t cmd)
{
    W25_CS_LOW();
    (void)spi_xfer(cmd);
}

static void send_addr(uint32_t addr)
{
    (void)spi_xfer((uint8_t)(addr >> 16));
    (void)spi_xfer((uint8_t)(addr >> 8));
    (void)spi_xfer((uint8_t)addr);
}

/**
  * 函    数：等 W25Q16 内部操作结束（读状态寄存器 1 的 BUSY 位，轮询）
  * 参    数：timeout_ms 超时，毫秒（页编程典型 0.7~3ms，扇区擦除典型 45~400ms）
  * 返 回 值：0 = 已空闲；-1 = 超时（芯片不在/坏片/上电未稳）
  * 注    意：原实现是裸 while(BUSY)，片子在总线上但不应答时主循环永久卡死，
  *           TPL5010 也会因为一圈超 1s 而复位；这里加超时并把错误返回给调用者。
  */
static int wait_busy(uint32_t timeout_ms)
{
    uint32_t t0 = Board_Millis();

    W25_CS_LOW();
    (void)spi_xfer(W25_CMD_READ_STATUS1);
    while (spi_xfer(0xFFu) & 0x01u)
    {
        /* 整片擦除最长可达 30s，远超 1s 看门狗：忙等期间必须喂狗，
           否则 CLI `flash erase` 一定被 TPL5010 复位。 */
        Board_Watchdog_Feed();
        if ((Board_Millis() - t0) >= timeout_ms)
        {
            W25_CS_HIGH();
            return -1;
        }
    }
    W25_CS_HIGH();
    return 0;
}

int W25Q16_Init(void)
{
    GPIO_InitTypeDef gpio = {0};

    __HAL_RCC_GPIOB_CLK_ENABLE();

    /* CS/CLK/MOSI 推挽输出，MISO 上拉输入。 */
    HAL_GPIO_WritePin(W25_CS_PORT, W25_CS_PIN, GPIO_PIN_SET);
    HAL_GPIO_WritePin(W25_CLK_PORT, W25_CLK_PIN, GPIO_PIN_RESET);

    gpio.Pin = W25_CS_PIN | W25_CLK_PIN | W25_MOSI_PIN;
    gpio.Mode = GPIO_MODE_OUTPUT_PP;
    gpio.Speed = GPIO_SPEED_FREQ_HIGH;
    HAL_GPIO_Init(GPIOB, &gpio);

    gpio.Pin = W25_MISO_PIN;
    gpio.Mode = GPIO_MODE_INPUT;
    gpio.Pull = GPIO_PULLUP;
    HAL_GPIO_Init(GPIOB, &gpio);

    W25_CS_HIGH();
    Delay_Us(10);

    s_jedec = W25Q16_JedecId();
    return (s_jedec == 0xEF4015u) ? 0 : -1;
}

uint32_t W25Q16_JedecId(void)
{
    uint32_t id;

    send_cmd(W25_CMD_JEDEC_ID);
    id  = (uint32_t)spi_xfer(0xFFu) << 16;
    id |= (uint32_t)spi_xfer(0xFFu) << 8;
    id |= (uint32_t)spi_xfer(0xFFu);
    W25_CS_HIGH();

    return id;
}

int W25Q16_Read(uint32_t addr, uint8_t *buf, uint32_t len)
{
    if (buf == 0 || len == 0)
    {
        return -1;
    }

    send_cmd(W25_CMD_READ_DATA);
    send_addr(addr);
    for (uint32_t i = 0; i < len; i++)
    {
        buf[i] = spi_xfer(0xFFu);
    }
    W25_CS_HIGH();

    return 0;
}

int W25Q16_WritePage(uint32_t addr, const uint8_t *buf, uint32_t len)
{
    if (buf == 0 || len == 0 || len > 256)
    {
        return -1;
    }
    /* 不允许跨页：调用者必须按页拆。 */
    if (((addr & 0xFFu) + len) > 256u)
    {
        return -1;
    }

    send_cmd(W25_CMD_WRITE_ENABLE);
    W25_CS_HIGH();

    send_cmd(W25_CMD_PAGE_PROGRAM);
    send_addr(addr);
    for (uint32_t i = 0; i < len; i++)
    {
        (void)spi_xfer(buf[i]);
    }
    W25_CS_HIGH();
    return wait_busy(2000U);
}

int W25Q16_EraseSector(uint32_t addr)
{
    send_cmd(W25_CMD_WRITE_ENABLE);
    W25_CS_HIGH();

    send_cmd(W25_CMD_SECTOR_ERASE);
    send_addr(addr & ~0xFFFu);
    W25_CS_HIGH();
    return wait_busy(2000U);       /* 擦除典型 45~400ms，2s 足够 */
}

int W25Q16_EraseChip(void)
{
    send_cmd(W25_CMD_WRITE_ENABLE);
    W25_CS_HIGH();

    send_cmd(W25_CMD_CHIP_ERASE);
    W25_CS_HIGH();
    /* 整片擦除典型 5~10s，必然超过 TPL5010 的 1s 周期：只留给"看门狗关掉"的
       维护场景，CLI 刻意不暴露这条命令。超时给 30s，避免坏片永久卡死。 */
    return wait_busy(30000U);
}
