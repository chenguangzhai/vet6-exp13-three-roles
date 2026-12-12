/**
 * @file    i2c2_bus.c
 * @brief   PB10/PB11 软件 I2C（开漏）
 */
#include "i2c2_bus.h"
#include "main.h"
#include "board.h"

#define I2C_SCL_PORT  GPIOB
#define I2C_SCL_PIN   GPIO_PIN_10
#define I2C_SDA_PORT  GPIOB
#define I2C_SDA_PIN   GPIO_PIN_11

#define SCL_H()  HAL_GPIO_WritePin(I2C_SCL_PORT, I2C_SCL_PIN, GPIO_PIN_SET)
#define SCL_L()  HAL_GPIO_WritePin(I2C_SCL_PORT, I2C_SCL_PIN, GPIO_PIN_RESET)
#define SDA_H()  HAL_GPIO_WritePin(I2C_SDA_PORT, I2C_SDA_PIN, GPIO_PIN_SET)
#define SDA_L()  HAL_GPIO_WritePin(I2C_SDA_PORT, I2C_SDA_PIN, GPIO_PIN_RESET)
#define SDA_IN() HAL_GPIO_ReadPin(I2C_SDA_PORT, I2C_SDA_PIN)

static void i2c_delay(void)
{
    Delay_Us(5);
}

void I2C2_Init(void)
{
    GPIO_InitTypeDef gpio = {0};

    __HAL_RCC_GPIOB_CLK_ENABLE();

    gpio.Pin = I2C_SCL_PIN | I2C_SDA_PIN;
    gpio.Mode = GPIO_MODE_OUTPUT_OD;
    gpio.Pull = GPIO_PULLUP;
    gpio.Speed = GPIO_SPEED_FREQ_HIGH;
    HAL_GPIO_Init(GPIOB, &gpio);

    SCL_H();
    SDA_H();
    i2c_delay();
}

static void i2c_start(void)
{
    SDA_H();
    SCL_H();
    i2c_delay();
    SDA_L();
    i2c_delay();
    SCL_L();
}

static void i2c_stop(void)
{
    SDA_L();
    i2c_delay();
    SCL_H();
    i2c_delay();
    SDA_H();
    i2c_delay();
}

static void i2c_write_bit(uint8_t bit)
{
    if (bit)
    {
        SDA_H();
    }
    else
    {
        SDA_L();
    }
    i2c_delay();
    SCL_H();
    i2c_delay();
    SCL_L();
}

static uint8_t i2c_read_bit(void)
{
    uint8_t bit;

    SDA_H();          /* 释放 SDA，由上拉决定 */
    i2c_delay();
    SCL_H();
    i2c_delay();
    bit = (SDA_IN() == GPIO_PIN_SET) ? 1u : 0u;
    SCL_L();
    i2c_delay();

    return bit;
}

static void i2c_write_byte(uint8_t byte)
{
    for (uint8_t i = 0; i < 8; i++)
    {
        i2c_write_bit((byte & 0x80u) ? 1u : 0u);
        byte <<= 1;
    }
}

static uint8_t i2c_read_byte(uint8_t ack)
{
    uint8_t byte = 0;

    for (uint8_t i = 0; i < 8; i++)
    {
        byte = (uint8_t)((byte << 1) | i2c_read_bit());
    }
    i2c_write_bit(ack ? 0u : 1u); /* 0=ACK，1=NACK */

    return byte;
}

static uint8_t i2c_wait_ack(void)
{
    uint8_t nack;

    SDA_H();
    i2c_delay();
    SCL_H();
    i2c_delay();
    nack = (SDA_IN() == GPIO_PIN_SET) ? 1u : 0u;
    SCL_L();
    i2c_delay();

    return nack;
}

int I2C2_Probe(uint8_t addr7)
{
    i2c_start();
    i2c_write_byte((uint8_t)(addr7 << 1));
    int nack = i2c_wait_ack();
    i2c_stop();

    return nack ? -1 : 0;
}

int I2C2_ReadReg(uint8_t addr7, uint8_t reg, uint8_t *buf, uint16_t len)
{
    if (buf == 0 || len == 0)
    {
        return -1;
    }

    i2c_start();
    i2c_write_byte((uint8_t)(addr7 << 1));
    if (i2c_wait_ack())
    {
        i2c_stop();
        return -1;
    }
    i2c_write_byte(reg);
    if (i2c_wait_ack())
    {
        i2c_stop();
        return -1;
    }

    i2c_start(); /* repeated start */
    i2c_write_byte((uint8_t)((addr7 << 1) | 1u));
    if (i2c_wait_ack())
    {
        i2c_stop();
        return -1;
    }

    for (uint16_t i = 0; i < len; i++)
    {
        buf[i] = i2c_read_byte((i + 1u) < len);
    }
    i2c_stop();

    return 0;
}

int I2C2_WriteReg(uint8_t addr7, uint8_t reg, const uint8_t *buf, uint16_t len)
{
    if (buf == 0 || len == 0)
    {
        return -1;
    }

    i2c_start();
    i2c_write_byte((uint8_t)(addr7 << 1));
    if (i2c_wait_ack())
    {
        i2c_stop();
        return -1;
    }
    i2c_write_byte(reg);
    if (i2c_wait_ack())
    {
        i2c_stop();
        return -1;
    }
    for (uint16_t i = 0; i < len; i++)
    {
        i2c_write_byte(buf[i]);
        if (i2c_wait_ack())
        {
            i2c_stop();
            return -1;
        }
    }
    i2c_stop();

    return 0;
}

uint8_t I2C2_Scan(uint8_t *found, uint8_t max)
{
    uint8_t n = 0;

    for (uint8_t addr = 0x08; addr <= 0x77; addr++)
    {
        if (I2C2_Probe(addr) == 0)
        {
            if (found != 0 && n < max)
            {
                found[n] = addr;
            }
            n++;
        }
    }

    return n;
}