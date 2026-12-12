/**
  * 模拟量传感器：光照（PC0/ADC1_IN10）+ 烟雾（PC1/ADC1_IN11）
  *
  * 官方依据：节点工程 HARDWARE/ADC_SENSOR/adc_sensor.c
  *   光照 0~10V 变送器，板上 20k/10k 分压 ⇒ 传感器电压 = ADC 电压 × 3
  *        lux = vol(V) × 3 × (200000 / 10)
  *   烟雾 4~20mA 经 160Ω 采样
  *        mA  = vol(mV) / 160
  *        ppm = (mA - 4) × 10000 / 16
  *
  * 与官方实现的区别（方案 §3.2 已定）：
  *   官方每次读都阻塞轮询 8 次；这里 ADC 扫描 + DMA 由 .ioc / Core/Src/adc.c
  *   统一配置成连续转换，DMA 循环刷新 g_adc_dma_buf[]，本模块每 20ms 取一次
  *   最新值做 8 点滑动平均。好处：不碰外设配置、不阻塞、抗抖动。
  */
#include "adc_sensor.h"
#include "adc.h"
#include "board.h"
#include "uart_app.h"

#if ADC_SENSOR_ENABLE

/* 采样节拍与平滑窗口 */
#define ADC_SENSOR_TICK_MS      20U
#define ADC_SENSOR_AVG_N        8U

static uint16_t s_avg[ADC_DMA_CH_NUM][ADC_SENSOR_AVG_N];
static uint8_t  s_avg_pos;
static uint8_t  s_avg_fill;
static uint16_t s_raw[ADC_DMA_CH_NUM];      /* 平滑后的原始值 */
static uint16_t s_mv[ADC_DMA_CH_NUM];
static uint32_t s_lux;
static uint16_t s_smoke;
static uint32_t s_last_ms;
static uint8_t  s_started;

/* ==================== 换算（纯函数，自检也用它） ==================== */

static uint16_t adc_raw_to_mv(uint16_t raw)
{
    uint32_t mv = (uint32_t)raw * ADC_SENSOR_VREF_MV;
    mv /= ADC_SENSOR_FULL;
    if (mv > ADC_SENSOR_VREF_MV)
    {
        mv = ADC_SENSOR_VREF_MV;
    }
    return (uint16_t)mv;
}

/* 光照：mv → lx。传感器电压 = ADC 电压 × 3，10V 对应 200000 lx。 */
static uint32_t adc_mv_to_lux(uint16_t mv)
{
    uint32_t lux = (uint32_t)mv * 3U;          /* 传感器 mV */
    lux = lux * ADC_SENSOR_LUX_MAX;            /* × 200000 */
    lux /= 10000U;                             /* ÷ 10000mV */
    if (lux > ADC_SENSOR_LUX_MAX)
    {
        lux = ADC_SENSOR_LUX_MAX;
    }
    return lux;
}

/* 烟雾：mv → ppm。160Ω 采样，4mA=0ppm，20mA=10000ppm。 */
static uint16_t adc_mv_to_smoke(uint16_t mv)
{
    uint32_t ma_x1000 = (uint32_t)mv * 1000U / 160U;   /* mA × 1000 */
    uint32_t ppm;

    if (ma_x1000 <= 4000U)
    {
        return 0;                                       /* 低于 4mA：断线/预热，按 0 处理 */
    }
    ppm = (ma_x1000 - 4000U) * (ADC_SENSOR_SMOKE_MAX / 16U);
    ppm /= 1000U;
    if (ppm > ADC_SENSOR_SMOKE_MAX)
    {
        ppm = ADC_SENSOR_SMOKE_MAX;
    }
    return (uint16_t)ppm;
}

/* ==================== 接口 ==================== */

void Adc_Sensor_Init(void)
{
    uint8_t i;
    uint8_t j;

    for (i = 0; i < ADC_DMA_CH_NUM; i++)
    {
        s_avg[i][0] = 0;
        for (j = 1; j < ADC_SENSOR_AVG_N; j++)
        {
            s_avg[i][j] = 0;
        }
        s_raw[i] = 0;
        s_mv[i] = 0;
    }
    s_avg_pos = 0;
    s_avg_fill = 0;
    s_lux = 0;
    s_smoke = 0;
    s_last_ms = Board_Millis();
    /* 注意：这里不清 s_started —— main.c 已先调过 Adc_HwInit()，清掉会停掉任务 */

    Adc_HwInit();
}

/**
  * 函    数：ADC 硬件启动（自校准 + 循环 DMA），与角色无关
  * 说    明：main.c 在 MX_ADC1_Init() 之后无条件调用一次。
  *           电机节点（NODE2）不开采集任务，但 ADC 按键要用到同一份 DMA 缓冲，
  *           所以这一步不能只放在 NODE1 的 Role_Init 里。
  *           static 防重入：二次校准会停掉 ADC，让 DMA 停在半路。
  */
void Adc_HwInit(void)
{
    static uint8_t s_hw_ok;

    if (s_hw_ok != 0U)
    {
        return;
    }

    /* 自校准必须在 ADC 停止时做；之后启动 DMA 连续扫描，缓冲自动刷新。 */
    if (HAL_ADCEx_Calibration_Start(&hadc1) != HAL_OK)
    {
        Uart_Printf(UART_Debug, "[ADC] calibration failed\r\n");
        return;
    }
    if (HAL_ADC_Start_DMA(&hadc1, (uint32_t *)g_adc_dma_buf, ADC_DMA_CH_NUM) != HAL_OK)
    {
        Uart_Printf(UART_Debug, "[ADC] start dma failed\r\n");
        return;
    }
    s_started = 1;
    s_hw_ok = 1;
}

void Adc_Sensor_Task(void)
{
    uint32_t now = Board_Millis();
    uint8_t  i;
    uint32_t sum;

    if (!s_started)
    {
        return;
    }
    if ((now - s_last_ms) < ADC_SENSOR_TICK_MS)
    {
        return;
    }
    s_last_ms = now;

    for (i = 0; i < ADC_DMA_CH_NUM; i++)
    {
        s_avg[i][s_avg_pos] = g_adc_dma_buf[i];
    }
    s_avg_pos = (uint8_t)((s_avg_pos + 1U) % ADC_SENSOR_AVG_N);
    if (s_avg_fill < ADC_SENSOR_AVG_N)
    {
        s_avg_fill++;
    }

    for (i = 0; i < ADC_DMA_CH_NUM; i++)
    {
        uint8_t k;
        sum = 0;
        for (k = 0; k < s_avg_fill; k++)
        {
            sum += s_avg[i][k];
        }
        s_raw[i] = (uint16_t)(sum / s_avg_fill);
        s_mv[i] = adc_raw_to_mv(s_raw[i]);
    }

    s_lux = adc_mv_to_lux(s_mv[ADC_IDX_LUX]);
    s_smoke = adc_mv_to_smoke(s_mv[ADC_IDX_SMOKE]);
}

uint16_t Adc_Sensor_Raw(uint8_t idx)
{
    if (idx >= ADC_DMA_CH_NUM)
    {
        return 0;
    }
    /* 还没跑过一轮 Task 时直接给 DMA 的瞬时值，便于上电自检立刻有数 */
    if (s_avg_fill == 0U)
    {
        return g_adc_dma_buf[idx];
    }
    return s_raw[idx];
}

uint16_t Adc_Sensor_Mv(uint8_t idx)
{
    if (idx >= ADC_DMA_CH_NUM)
    {
        return 0;
    }
    return adc_raw_to_mv(Adc_Sensor_Raw(idx));
}

uint32_t Adc_Sensor_Lux(void)
{
    return s_lux;
}

uint16_t Adc_Sensor_SmokePpm(void)
{
    return s_smoke;
}

int Adc_Sensor_SelfTest(void)
{
    /* 1：raw→mV 的两个端点与中点 */
    if (adc_raw_to_mv(0) != 0U)                        { return 1; }
    if (adc_raw_to_mv(ADC_SENSOR_FULL) > ADC_SENSOR_VREF_MV) { return 1; }
    if (adc_raw_to_mv(2048) < 1640U || adc_raw_to_mv(2048) > 1660U) { return 1; }

    /* 2：0V → 0 lx */
    if (adc_mv_to_lux(0) != 0U)                        { return 2; }
    /* 3：10V 传感器（ADC 侧 3333mV，但 VDDA 只有 3300mV，按 3300 算 ≈198000 lx） */
    if (adc_mv_to_lux(3300) < 197000U || adc_mv_to_lux(3300) > 199000U) { return 3; }
    /* 4：限幅 */
    if (adc_mv_to_lux(5000) != ADC_SENSOR_LUX_MAX)     { return 4; }

    /* 5：4mA → 640mV → 0ppm */
    if (adc_mv_to_smoke(640) != 0U)                    { return 5; }
    /* 6：20mA → 3200mV → 10000ppm */
    if (adc_mv_to_smoke(3200) != ADC_SENSOR_SMOKE_MAX) { return 6; }
    /* 7：超量程限幅 + 断线(0mV)按 0 处理 */
    if (adc_mv_to_smoke(4000) != ADC_SENSOR_SMOKE_MAX) { return 7; }
    if (adc_mv_to_smoke(0) != 0U)                      { return 7; }

    return 0;
}

#else  /* ADC_SENSOR_ENABLE == 0 */

void Adc_Sensor_Init(void) { }
void Adc_Sensor_Task(void) { }
uint16_t Adc_Sensor_Raw(uint8_t idx) { (void)idx; return 0; }
uint16_t Adc_Sensor_Mv(uint8_t idx) { (void)idx; return 0; }
uint32_t Adc_Sensor_Lux(void) { return 0; }
uint16_t Adc_Sensor_SmokePpm(void) { return 0; }
int Adc_Sensor_SelfTest(void) { return 0; }

#endif /* ADC_SENSOR_ENABLE */