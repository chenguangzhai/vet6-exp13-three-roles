/**
 * @file    pwm_light.c
 * @brief   PA0(TIM2_CH1) 0~10V 调光输出实现
 *
 * 与例程 05_实验5-PWM可调灯 的对应关系：
 *   例程 timer.c:76-107  TIM2_PWM_Init(999, 71)   -> 1kHz，PWM2
 *   例程 main.c:38-39    TIM_SetCompare1(1000)    -> 0% 亮度
 *   例程 adc_key.c:120-149  CCR = 1000 - 亮度*10
 * HAL 侧：tim.c 已把 TIM2 CH1 配成 PWM2，ARR=999，Pulse 初值 1000。
 */
#include "pwm_light.h"

#include "main.h"
#include "tim.h"

/* CCR 满量程：取 ARR+1，写成 1000 使“亮度 0%”正好是 CCR=1000（>ARR，PWM2 恒低）。 */
#define PWM_LIGHT_CCR_FULL   1000U
#define PWM_LIGHT_STEP       10U    /* 1% 亮度 = 10 个计数 */
#define PWM_LIGHT_MAX        100U

static uint8_t s_percent;

void PwmLight_Init(void)
{
  s_percent = 0U;
  __HAL_TIM_SET_COMPARE(&htim2, TIM_CHANNEL_1, PWM_LIGHT_CCR_FULL);
  (void)HAL_TIM_PWM_Start(&htim2, TIM_CHANNEL_1);
}

uint8_t PwmLight_Set(uint8_t percent)
{
  if (percent > PWM_LIGHT_MAX)
  {
    percent = PWM_LIGHT_MAX;
  }
  s_percent = percent;
  __HAL_TIM_SET_COMPARE(&htim2, TIM_CHANNEL_1,
                        (uint32_t)(PWM_LIGHT_CCR_FULL - ((uint16_t)percent * PWM_LIGHT_STEP)));
  return s_percent;
}

uint8_t PwmLight_Get(void)
{
  return s_percent;
}