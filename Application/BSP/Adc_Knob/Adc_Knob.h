/**
  * ADC 旋钮：电位器电压采集
  *
  * 分工：
  *   Core/Src/adc.c  CubeMX 生成，只负责「ADC1 外设怎么配」
  *   本文件          负责「每 20ms 采一次、滤个波、换算成毫伏」
  *
  * 为什么要滤波：电位器这类器件的滑臂在静止时也会有 ±1~2 LSB 的抖动，
  * 直接拿去显示，末位会一直跳。一阶低通（新值占 1/4）足够，且不占内存。
  *
 * VET6(LQFP144) 三路：PC0=ADC1_IN10(光照)、PC1=ADC1_IN11(烟雾)、PC2=ADC1_IN12(ADC 按键)。
 * 通道顺序与 CubeMX 的 Rank 一致：Rank1=CH10(PC0)、Rank2=CH11(PC1)、Rank3=CH12(PC2)。
 * PC2 这一路同时是 ADC 矩阵按键：Adc_Knob_KeyScan() 按电压区间分出键 1~4。
 */
#ifndef __ADC_KNOB_H
#define __ADC_KNOB_H

#include <stdint.h>

/* 通道数：0=PC0(光照)、1=PC1(烟雾)、2=PC2(ADC 按键)。
   必须与 adc.c 的 Rank 顺序一致：Rank1 进 s_raw[0]，Rank2 进 s_raw[1]，Rank3 进 s_raw[2]。 */
#define ADC_KNOB_NUM    3U

/**
  * 函    数：初始化 —— ADC 上电校准 + 清零滤波状态
  * 参    数：无
  * 返 回 值：无
  * 注    意：必须在 MX_ADC1_Init() 之后调用。
  *           F1 的 ADC 每次上电都要校准一次，不校准读数会整体偏移几十个 LSB。
  */
void Adc_Knob_Init(void);

/**
  * 函    数：主循环轮询 —— 每 20ms 采一轮
  * 参    数：无
  * 返 回 值：1 = 本轮采到了新值（调用方据此决定要不要重算/刷新显示）
  *           0 = 还没到采样时刻
  * 注    意：非阻塞。采样本身约 6us（(55.5+12.5) 周期 @12MHz），
  *           对主循环无感。
  */
uint8_t Adc_Knob_Task(void);

/**
  * 函    数：取原始值
  * 参    数：idx —— 0 = PC0 那一路
  * 返 回 值：12 位 ADC 原始值 0~4095；idx 越界返回 0
  */
uint16_t Adc_Knob_Raw(uint8_t idx);

/**
  * 函    数：取滤波后的毫伏值
  * 参    数：idx —— 0 = PC0 那一路
  * 返 回 值：0~3300 mV；idx 越界返回 0
  */
uint16_t Adc_Knob_MilliVolt(uint8_t idx);

/**
  * 函    数：扫描 PC2 上的 ADC 矩阵按键
  * 参    数：无
  * 返 回 值：0 = 无键，1~4 = 对应档位（与例程 05 的电压区间一一对应）
  * 注    意：非阻塞：内部用毫秒时间戳做 50ms 复采样消抖，必须在 Adc_Knob_Task()
  *           周期调用（20ms 一拍）后由本函数取结果。
  *           档位区间与参考例程 05_实验5-PWM可调灯与ADC按键控制/.../HARDWARE/
  *           ADC_KEY/adc_key.c 一一对应（完整路径与行号见 Adc_Knob.c 的宏定义处）：
  *             1 → 0.40~0.70 V   2 → 0.80~1.10 V
  *             3 → 1.15~1.35 V   4 → 1.36~1.90 V
  *           返回的是「电平」：按住不放会持续返回同一档位，松手立刻回 0。
  */
uint8_t Adc_Knob_KeyScan(void);

#endif
