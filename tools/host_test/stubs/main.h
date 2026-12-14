/**
  * 宿主测试用 main.h 替身：只提供 board.c 引脚表需要的 Port/Pin 宏。
  * 真实工程里这些宏由 CubeMX 生成（Core/Inc/main.h），宿主上无意义，
  * 这里给互不相同的假值，保证 board.c 能编译；测试不依赖具体引脚号。
  */
#ifndef HOST_STUB_MAIN_H
#define HOST_STUB_MAIN_H

#include "stm32f1xx_hal.h"

#define LED1_GPIO_Port    ((GPIO_TypeDef *)(uintptr_t)0x01U)
#define LED1_Pin          0x2000U
#define LED2_GPIO_Port    ((GPIO_TypeDef *)(uintptr_t)0x02U)
#define LED2_Pin          0x4000U
#define LED3_GPIO_Port    ((GPIO_TypeDef *)(uintptr_t)0x03U)
#define LED3_Pin          0x8000U
#define BEEP_GPIO_Port    ((GPIO_TypeDef *)(uintptr_t)0x04U)
#define BEEP_Pin          0x0200U
#define WD_FEED_GPIO_Port ((GPIO_TypeDef *)(uintptr_t)0x05U)
#define WD_FEED_Pin       0x0100U
#define KEY1_GPIO_Port    ((GPIO_TypeDef *)(uintptr_t)0x06U)
#define KEY1_Pin          0x0008U
#define KEY2_GPIO_Port    ((GPIO_TypeDef *)(uintptr_t)0x07U)
#define KEY2_Pin          0x2000U

#endif /* HOST_STUB_MAIN_H */
