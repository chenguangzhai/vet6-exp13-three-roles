/**
  * 宿主测试用最小 HAL 替身（只覆盖 board.c 实际用到的符号）
  *
  * 目的：让 tools/host_test 能用桌面 gcc 编译真实的 Application/BSP/Board/board.c，
  * 从而直接测试 Board_FmtFixed1 / Timer_* 的行为，而不是另写一份"等价实现"。
  * 本文件只被宿主测试的 -I stubs 前置路径使用，不参与固件构建。
  */
#ifndef HOST_STUB_STM32F1XX_HAL_H
#define HOST_STUB_STM32F1XX_HAL_H

#include <stdint.h>

typedef enum
{
    GPIO_PIN_RESET = 0,
    GPIO_PIN_SET   = 1
} GPIO_PinState;

/* 只当不透明指针用：board.c 原样存进结构体，从不访问字段 */
typedef struct
{
    uint32_t unused;
} GPIO_TypeDef;

void HAL_GPIO_WritePin(GPIO_TypeDef *GPIOx, uint16_t GPIO_Pin, GPIO_PinState PinState);
void HAL_GPIO_TogglePin(GPIO_TypeDef *GPIOx, uint16_t GPIO_Pin);
GPIO_PinState HAL_GPIO_ReadPin(GPIO_TypeDef *GPIOx, uint16_t GPIO_Pin);
uint32_t HAL_GetTick(void);

extern uint32_t SystemCoreClock;

/* CMSIS 的 DWT / CoreDebug 在宿主上只需"能编译、可读写" */
typedef struct
{
    volatile uint32_t CTRL;
    volatile uint32_t CYCCNT;
} DWT_TypeDef;

typedef struct
{
    volatile uint32_t DEMCR;
} CoreDebug_TypeDef;

extern DWT_TypeDef     g_host_dwt;
extern CoreDebug_TypeDef g_host_coredebug;

#define DWT        (&g_host_dwt)
#define CoreDebug  (&g_host_coredebug)

#define CoreDebug_DEMCR_TRCENA_Msk   0x01000000U
#define DWT_CTRL_CYCCNTENA_Msk       0x00000001U

#endif /* HOST_STUB_STM32F1XX_HAL_H */
