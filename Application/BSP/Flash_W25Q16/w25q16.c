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

static void wait_busy(void)
{
    W25_CS_LOW();
    (void)spi_xfer(W25_CMD_READ_STATUS1);
    while (spi_xfer(0xFFu) & 0x01u)
    {
    }
    W25_CS_HIGH();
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
    wait_busy();

    return 0;
}

int W25Q16_EraseSector(uint32_t addr)
{
    send_cmd(W25_CMD_WRITE_ENABLE);
    W25_CS_HIGH();

    send_cmd(W25_CMD_SECTOR_ERASE);
    send_addr(addr & ~0xFFFu);
    W25_CS_HIGH();
    wait_busy();

    return 0;
}

int W25Q16_EraseChip(void)
{
    send_cmd(W25_CMD_WRITE_ENABLE);
    W25_CS_HIGH();

    send_cmd(W25_CMD_CHIP_ERASE);
    W25_CS_HIGH();
    wait_busy();

    return 0;
}
