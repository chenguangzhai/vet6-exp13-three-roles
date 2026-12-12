/**
 * @file    pwm_light.h
 * @brief   PA0(TIM2_CH1) 0~10V 调光输出
 *
 * 对齐官方例程 05_实验5-PWM可调灯：TIM2 PSC=71/ARR=999 -> 1kHz，PWM2 模式，
 * 占空比 = 亮度%，CCR = 1000 - 亮度*10，CCR=1000 时恒低 = 0%（灯最暗）。
 */
#ifndef PWM_LIGHT_H
#define PWM_LIGHT_H

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/* 启动 PWM 通道，亮度从 0% 开始。 */
void PwmLight_Init(void);

/* 设置亮度 0~100（%），返回实际生效值。 */
uint8_t PwmLight_Set(uint8_t percent);

/* 当前亮度 0~100。 */
uint8_t PwmLight_Get(void);

#ifdef __cplusplus
}
#endif

#endif /* PWM_LIGHT_H */