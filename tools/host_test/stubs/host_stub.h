/**
  * 宿主桩的控制接口（测试代码用）
  */
#ifndef HOST_STUB_H
#define HOST_STUB_H

#include <stdint.h>

/* 设置 HAL_GetTick() 的返回值，从而驱动 board.c 的 Timer_* */
void HostStub_SetTick(uint32_t ms);

/* 记录 HAL_GPIO_WritePin 的调用（board.c 的 GPIO 层冒烟测试可查） */
uint32_t HostStub_WriteCount(void);
uint32_t HostStub_LastPin(void);
int      HostStub_LastLevel(void);

#endif /* HOST_STUB_H */
