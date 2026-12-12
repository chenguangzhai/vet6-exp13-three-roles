/**
 * @file    w5500.c
 * @brief   W5500 软件 SPI 寄存器访问（PA4~PA7 / PC4 / PC5）
 */
#include "w5500.h"
#include "main.h"
#include "board.h"

/* PA4=CS, PA5=CLK, PA6=MISO, PA7=MOSI, PC4=INT, PC5=RST；均未进 .ioc。 */
#define ETH_CS_PORT    GPIOA
#define ETH_CS_PIN     GPIO_PIN_4
#define ETH_CLK_PORT   GPIOA
#define ETH_CLK_PIN    GPIO_PIN_5
#define ETH_MISO_PORT  GPIOA
#define ETH_MISO_PIN   GPIO_PIN_6
#define ETH_MOSI_PORT  GPIOA
#define ETH_MOSI_PIN   GPIO_PIN_7
#define ETH_INT_PORT   GPIOC
#define ETH_INT_PIN    GPIO_PIN_4
#define ETH_RST_PORT   GPIOC
#define ETH_RST_PIN    GPIO_PIN_5

#define ETH_CS_LOW()   HAL_GPIO_WritePin(ETH_CS_PORT,  ETH_CS_PIN,  GPIO_PIN_RESET)
#define ETH_CS_HIGH()  HAL_GPIO_WritePin(ETH_CS_PORT,  ETH_CS_PIN,  GPIO_PIN_SET)
#define ETH_CLK_LOW()  HAL_GPIO_WritePin(ETH_CLK_PORT, ETH_CLK_PIN, GPIO_PIN_RESET)
#define ETH_CLK_HIGH() HAL_GPIO_WritePin(ETH_CLK_PORT, ETH_CLK_PIN, GPIO_PIN_SET)
#define ETH_MOSI(v)    HAL_GPIO_WritePin(ETH_MOSI_PORT, ETH_MOSI_PIN, (v) ? GPIO_PIN_SET : GPIO_PIN_RESET)
#define ETH_MISO()     HAL_GPIO_ReadPin(ETH_MISO_PORT, ETH_MISO_PIN)

static uint8_t s_version;

static uint8_t spi_xfer(uint8_t out)
{
    uint8_t in = 0;
    for (uint8_t i = 0; i < 8; i++)
    {
        ETH_MOSI(out & 0x80u);
        out <<= 1;
        ETH_CLK_HIGH();
        Delay_Us(1);
        in = (uint8_t)((in << 1) | (ETH_MISO() == GPIO_PIN_SET ? 1u : 0u));
        ETH_CLK_LOW();
        Delay_Us(1);
    }
    return in;
}

static void open_frame(uint16_t addr, uint8_t bsb, uint8_t write)
{
    ETH_CS_LOW();
    (void)spi_xfer((uint8_t)(addr >> 8));
    (void)spi_xfer((uint8_t)addr);
    (void)spi_xfer((uint8_t)((bsb << 3) | (write ? 0x04u : 0x00u)));
}

int W5500_Init(void)
{
    GPIO_InitTypeDef gpio = {0};

    __HAL_RCC_GPIOA_CLK_ENABLE();
    __HAL_RCC_GPIOC_CLK_ENABLE();

    gpio.Mode = GPIO_MODE_OUTPUT_PP;
    gpio.Speed = GPIO_SPEED_FREQ_HIGH;
    gpio.Pin = ETH_CS_PIN | ETH_CLK_PIN | ETH_MOSI_PIN;
    HAL_GPIO_Init(GPIOA, &gpio);
    gpio.Pin = ETH_RST_PIN;
    HAL_GPIO_Init(GPIOC, &gpio);

    ETH_CS_HIGH();
    ETH_CLK_LOW();
    HAL_GPIO_WritePin(ETH_RST_PORT, ETH_RST_PIN, GPIO_PIN_RESET);
    Delay_Ms(2);
    HAL_GPIO_WritePin(ETH_RST_PORT, ETH_RST_PIN, GPIO_PIN_SET);
    Delay_Ms(60);

    gpio.Pin = ETH_MISO_PIN;
    gpio.Mode = GPIO_MODE_INPUT;
    gpio.Pull = GPIO_PULLUP;
    HAL_GPIO_Init(GPIOA, &gpio);

    gpio.Pin = ETH_INT_PIN;
    gpio.Mode = GPIO_MODE_INPUT;
    gpio.Pull = GPIO_PULLUP;
    HAL_GPIO_Init(GPIOC, &gpio);

    s_version = W5500_Read8(0x0000u, W5500_BSB_COMMON);
    return (s_version == 0x04u) ? 0 : -1;
}

uint8_t W5500_Version(void)
{
    return s_version;
}

uint8_t W5500_Read8(uint16_t addr, uint8_t bsb)
{
    uint8_t v;
    open_frame(addr, bsb, 0);
    v = spi_xfer(0xFFu);
    ETH_CS_HIGH();
    return v;
}

void W5500_Write8(uint16_t addr, uint8_t bsb, uint8_t value)
{
    open_frame(addr, bsb, 1);
    (void)spi_xfer(value);
    ETH_CS_HIGH();
}

uint16_t W5500_Read16(uint16_t addr, uint8_t bsb)
{
    uint16_t v;
    open_frame(addr, bsb, 0);
    v  = (uint16_t)spi_xfer(0xFFu) << 8;
    v |= (uint16_t)spi_xfer(0xFFu);
    ETH_CS_HIGH();
    return v;
}

void W5500_Write16(uint16_t addr, uint8_t bsb, uint16_t value)
{
    open_frame(addr, bsb, 1);
    (void)spi_xfer((uint8_t)(value >> 8));
    (void)spi_xfer((uint8_t)value);
    ETH_CS_HIGH();
}

void W5500_ReadBuf(uint16_t addr, uint8_t bsb, uint8_t *buf, uint16_t len)
{
    open_frame(addr, bsb, 0);
    for (uint16_t i = 0; i < len; i++)
    {
        buf[i] = spi_xfer(0xFFu);
    }
    ETH_CS_HIGH();
}

void W5500_WriteBuf(uint16_t addr, uint8_t bsb, const uint8_t *buf, uint16_t len)
{
    open_frame(addr, bsb, 1);
    for (uint16_t i = 0; i < len; i++)
    {
        (void)spi_xfer(buf[i]);
    }
    ETH_CS_HIGH();
}