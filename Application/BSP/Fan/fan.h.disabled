/**
  * 风扇 PWM 底层：PC6 = TIM8_CH1（原理图新底板 OUT1 → Q1 AO3400A → CN1）
  *
  * TIM8 的时基（PSC/ARR/PWM 模式）和 PC6 引脚模式都由 CubeMX 在 .ioc 里配好、
  * Generate Code 生成（MX_TIM8_Init + HAL_TIM_MspPostInit）；本模块只启动 PWM
  * 和设占空比。要改 PWM 频率请改 .ioc，不要在这里加宏——两处定义会漂移。
  * 副作用：独占 TIM8 与 PC6；该脚在原理图只接风扇，不与现有按键/串口冲突。
  */
#ifndef __FAN_H
#define __FAN_H

#include <stdint.h>

void Fan_Init(void);
void Fan_SetDuty(uint8_t duty);   /* 0=停，100=全速；>100 按 100 处理 */
uint8_t Fan_GetDuty(void);
void Fan_On(void);                /* 全速 */
void Fan_Off(void);               /* 停 */

#endif /* __FAN_H */
