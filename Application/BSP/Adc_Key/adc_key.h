/**
  * ADC 矩阵按键（PC2 / ADC1_IN12）—— 官方实验 13 节点「ADC_KEY」
  *
  * 官方依据：节点工程 HARDWARE/ADC_KEY/adc_key.c 与任务书电压分档
  *   UP    0.40 ~ 0.70 V   电机节点里 = 机械回零
  *   DOWN  0.80 ~ 1.10 V   = 急停
  *   LEFT  1.15 ~ 1.35 V   = 绝对坐标 0xFFFE7000
  *   RIGHT 1.36 ~ 1.90 V   = 绝对坐标 0xC800
  *   其余/悬空 = 无键
  *
  * 非阻塞消抖（官方是 delay_ms(50) 再采一次，这里不能真延时）：
  *   命中某个档 → 记候选键 + 时刻 → 50ms 后复采，仍同档才算一次按键，
  *   返回后清候选，所以「按住不放」只报一次，边沿由上层处理。
  *
  * 依赖 adc_sensor.c 已启动的 DMA 扫描（下标 ADC_IDX_KEY）。
  */
#ifndef __ADC_KEY_H
#define __ADC_KEY_H

#include <stdint.h>
#include <stdbool.h>

/* 1 = 启用；0 = 整个模块编成空函数 */
#define ADC_KEY_ENABLE      1

/* 电压分档（mV），上下限含端点 */
#define ADC_KEY_UP_MIN      400U
#define ADC_KEY_UP_MAX      700U
#define ADC_KEY_DOWN_MIN    800U
#define ADC_KEY_DOWN_MAX    1100U
#define ADC_KEY_LEFT_MIN    1150U
#define ADC_KEY_LEFT_MAX    1350U
#define ADC_KEY_RIGHT_MIN   1360U
#define ADC_KEY_RIGHT_MAX   1900U

/* 消抖复采间隔 */
#define ADC_KEY_DEBOUNCE_MS 50U

typedef enum
{
    ADC_KEY_NONE  = 0,
    ADC_KEY_UP    = 1,
    ADC_KEY_DOWN  = 2,
    ADC_KEY_LEFT  = 3,
    ADC_KEY_RIGHT = 4
} adc_key_t;

/**
  * 函    数：初始化（只清状态；ADC 由 adc_sensor.c 负责启动）
  */
void AdcKey_Init(void);

/**
  * 函    数：周期任务（主循环调用，内部 20ms 采样 + 50ms 复采）
  */
void AdcKey_Task(void);

/**
  * 函    数：取一次按键事件（消费式：取走后清零，不会重复报）
  */
adc_key_t AdcKey_Get(void);

/**
  * 函    数：看当前按键（不消费）
  */
adc_key_t AdcKey_Peek(void);

/**
  * 函    数：把电压分档成键码（纯函数，自检用）
  * 参    数：mv 电压（mV）
  */
adc_key_t AdcKey_FromMv(uint16_t mv);

/**
  * 函    数：键码转短字符串（CLI/日志用）
  */
const char *AdcKey_Str(adc_key_t key);

#endif /* __ADC_KEY_H */