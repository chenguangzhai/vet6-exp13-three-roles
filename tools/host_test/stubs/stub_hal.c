/**
  * 宿主桩实现：HAL_GPIO_* / HAL_GetTick / DWT / Uart_Printf / Rs485Bus_*
  *
  * 只给"真实工程源码在桌面上编译链接"提供最小符号，不模拟任何硬件行为。
  * 各测试只调用纯逻辑函数（Board_FmtFixed1 / Timer_* / Modbus_CRC16 等），
  * 不调用 Delay_Us/Delay_Ms（DWT->CYCCNT 在宿主上不递增，会忙等）。
  */
#include <stdarg.h>
#include <stdio.h>
#include <string.h>

#include "stm32f1xx_hal.h"
#include "uart_app.h"
#include "rs485_bus.h"
#include "host_stub.h"

DWT_TypeDef       g_host_dwt;
CoreDebug_TypeDef g_host_coredebug;
uint32_t          SystemCoreClock = 72000000U;

static uint32_t s_tick;
static uint32_t s_write_count;
static uint32_t s_last_pin;
static int      s_last_level;

void HostStub_SetTick(uint32_t ms)
{
    s_tick = ms;
}

uint32_t HostStub_WriteCount(void) { return s_write_count; }
uint32_t HostStub_LastPin(void)    { return s_last_pin; }
int      HostStub_LastLevel(void)  { return s_last_level; }

uint32_t HAL_GetTick(void)
{
    return s_tick;
}

void HAL_GPIO_WritePin(GPIO_TypeDef *GPIOx, uint16_t GPIO_Pin, GPIO_PinState PinState)
{
    (void)GPIOx;
    s_write_count++;
    s_last_pin = GPIO_Pin;
    s_last_level = (PinState == GPIO_PIN_SET) ? 1 : 0;
}

void HAL_GPIO_TogglePin(GPIO_TypeDef *GPIOx, uint16_t GPIO_Pin)
{
    (void)GPIOx;
    (void)GPIO_Pin;
}

GPIO_PinState HAL_GPIO_ReadPin(GPIO_TypeDef *GPIOx, uint16_t GPIO_Pin)
{
    (void)GPIOx;
    (void)GPIO_Pin;
    return GPIO_PIN_SET;
}

/* 工程源码里 Uart_Printf 落到 USART1；宿主上直接打到 stdout，
   这样 Json_SelfTest 的失败行（如果有）能出现在测试输出里。 */
void Uart_Printf(uart_ch_t ch, const char *format, ...)
{
    va_list ap;

    (void)ch;
    if (format == NULL)
    {
        return;
    }
    va_start(ap, format);
    (void)vprintf(format, ap);
    va_end(ap);
}

/* ---- Rs485 总线桩：modbus_rtu.c 链接需要，测试不驱动事务 ---- */

void Rs485Bus_Init(void) { }

void Rs485Bus_Poll(void) { }

bool Rs485Bus_Acquire(rs485_owner_t owner)
{
    (void)owner;
    return false;
}

void Rs485Bus_Release(rs485_owner_t owner)
{
    (void)owner;
}

rs485_owner_t Rs485Bus_Owner(void)
{
    return RS485_OWNER_NONE;
}

bool Rs485Bus_IsFree(void)
{
    return true;
}

bool Rs485Bus_Send(const uint8_t *tx, uint16_t len, uint16_t timeout_ms)
{
    (void)tx;
    (void)len;
    (void)timeout_ms;
    return false;
}

int16_t Rs485Bus_TakeResponse(uint8_t *buf, uint16_t cap)
{
    (void)buf;
    (void)cap;
    return RS485_RX_TIMEOUT;
}

bool Rs485Bus_Waiting(void)
{
    return false;
}

uint32_t Rs485Bus_DroppedEcho(void)
{
    return 0U;
}

uint32_t Rs485Bus_Overflow(void)
{
    return 0U;
}
