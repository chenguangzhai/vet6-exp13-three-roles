/**
  * @file    touch.c
  * @brief   XPT2046 类电阻屏软 SPI 驱动，移植自官方 14-RFID 实验 HARDWARE/touch.c
  */
#include "touch.h"
#include "main.h"
#include "board.h"

#define TOUCH_CLK_PORT  GPIOC
#define TOUCH_CLK_PIN   GPIO_PIN_8
#define TOUCH_DIN_PORT  GPIOC
#define TOUCH_DIN_PIN   GPIO_PIN_7
#define TOUCH_DOUT_PORT GPIOD
#define TOUCH_DOUT_PIN  GPIO_PIN_13
#define TOUCH_CS_PORT   GPIOD
#define TOUCH_CS_PIN    GPIO_PIN_11
#define TOUCH_PEN_PORT  GPIOD
#define TOUCH_PEN_PIN   GPIO_PIN_10

#define TCLK_SET()  HAL_GPIO_WritePin(TOUCH_CLK_PORT, TOUCH_CLK_PIN, GPIO_PIN_SET)
#define TCLK_CLR()  HAL_GPIO_WritePin(TOUCH_CLK_PORT, TOUCH_CLK_PIN, GPIO_PIN_RESET)
#define TDIN_SET()  HAL_GPIO_WritePin(TOUCH_DIN_PORT, TOUCH_DIN_PIN, GPIO_PIN_SET)
#define TDIN_CLR()  HAL_GPIO_WritePin(TOUCH_DIN_PORT, TOUCH_DIN_PIN, GPIO_PIN_RESET)
#define TCS_SET()   HAL_GPIO_WritePin(TOUCH_CS_PORT, TOUCH_CS_PIN, GPIO_PIN_SET)
#define TCS_CLR()   HAL_GPIO_WritePin(TOUCH_CS_PORT, TOUCH_CS_PIN, GPIO_PIN_RESET)
#define TDIN_READ() (HAL_GPIO_ReadPin(TOUCH_DOUT_PORT, TOUCH_DOUT_PIN) == GPIO_PIN_SET)
#define PEN_DOWN()  (HAL_GPIO_ReadPin(TOUCH_PEN_PORT, TOUCH_PEN_PIN) == GPIO_PIN_RESET)

#define CMD_RDX 0xD0u
#define CMD_RDY 0x90u
#define READ_TIMES 5u
#define LOST_VAL   1u
#define ERR_RANGE  50u

static uint8_t  s_ready = 0U;
static uint32_t s_poll;
static touch_point_t s_touch;

/* 官方 USE_HORIZONTAL=0 的预设校准值，现场偏了用 touch cal 改。 */
static float   s_xfac = 0.0651714f;
static float   s_yfac = 0.0879140f;
static int16_t s_xoff = -13;
static int16_t s_yoff = -10;

/* 向触摸 IC 写一个字节，MSB 先发，上升沿有效。 */
static void tp_write_byte(uint8_t value)
{
    for (uint8_t i = 0U; i < 8U; i++)
    {
        if (value & 0x80U)
        {
            TDIN_SET();
        }
        else
        {
            TDIN_CLR();
        }
        value <<= 1;
        TCLK_CLR();
        Delay_Us(1U);
        TCLK_SET();
    }
}

/* 发命令字，再读 16 位（高 12 位有效）。 */
static uint16_t tp_read_ad(uint8_t cmd)
{
    uint16_t num = 0U;

    TCLK_CLR();
    TDIN_CLR();
    TCS_CLR();
    tp_write_byte(cmd);
    Delay_Us(6U);

    TCLK_CLR();
    Delay_Us(1U);
    TCLK_SET();
    Delay_Us(1U);
    TCLK_CLR();

    for (uint8_t i = 0U; i < 16U; i++)
    {
        num <<= 1;
        TCLK_CLR();
        Delay_Us(1U);
        TCLK_SET();
        if (TDIN_READ())
        {
            num |= 1U;
        }
    }
    num >>= 4;
    TCS_SET();
    return num;
}

/* 连续 5 次排序，去掉最大最小后取平均。 */
static uint16_t tp_read_xoy(uint8_t cmd)
{
    uint16_t buf[READ_TIMES];
    uint16_t tmp;

    for (uint8_t i = 0U; i < READ_TIMES; i++)
    {
        buf[i] = tp_read_ad(cmd);
    }
    for (uint8_t i = 0U; i < READ_TIMES - 1U; i++)
    {
        for (uint8_t j = (uint8_t)(i + 1U); j < READ_TIMES; j++)
        {
            if (buf[i] > buf[j])
            {
                tmp = buf[i];
                buf[i] = buf[j];
                buf[j] = tmp;
            }
        }
    }
    tmp = 0U;
    for (uint8_t i = LOST_VAL; i < READ_TIMES - LOST_VAL; i++)
    {
        tmp = (uint16_t)(tmp + buf[i]);
    }
    return (uint16_t)(tmp / (READ_TIMES - 2U * LOST_VAL));
}

/* 读 X/Y 物理 AD，官方实现恒返回成功。 */
static uint8_t tp_read_xy(uint16_t *x, uint16_t *y)
{
    *x = tp_read_xoy(CMD_RDX);
    *y = tp_read_xoy(CMD_RDY);
    return 1U;
}

/* 两次采样偏差在 ±50 内才认，取平均。 */
static uint8_t tp_read_xy2(uint16_t *x, uint16_t *y)
{
    uint16_t x1, y1, x2, y2;
    uint8_t ok;

    ok = tp_read_xy(&x1, &y1);
    if (ok == 0U)
    {
        return 0U;
    }
    ok = tp_read_xy(&x2, &y2);
    if (ok == 0U)
    {
        return 0U;
    }
    if (((x2 <= x1 && x1 < x2 + ERR_RANGE) || (x1 <= x2 && x2 < x1 + ERR_RANGE)) &&
        ((y2 <= y1 && y1 < y2 + ERR_RANGE) || (y1 <= y2 && y2 < y1 + ERR_RANGE)))
    {
        *x = (uint16_t)((x1 + x2) / 2U);
        *y = (uint16_t)((y1 + y2) / 2U);
        return 1U;
    }
    return 0U;
}

static float clamp_f(float v, float lo, float hi)
{
    if (v < lo)
    {
        return lo;
    }
    if (v > hi)
    {
        return hi;
    }
    return v;
}

/**
  * 函    数：初始化触摸屏控制器
  * 参    数：无
  * 返 回 值：无
  */
void Touch_Init(void)
{
    GPIO_InitTypeDef gpio = {0};
    uint16_t x, y;

    __HAL_RCC_GPIOC_CLK_ENABLE();
    __HAL_RCC_GPIOD_CLK_ENABLE();

    gpio.Mode = GPIO_MODE_OUTPUT_PP;
    gpio.Speed = GPIO_SPEED_FREQ_HIGH;
    gpio.Pin = TOUCH_CLK_PIN | TOUCH_DIN_PIN;
    HAL_GPIO_Init(TOUCH_CLK_PORT, &gpio);
    gpio.Pin = TOUCH_CS_PIN;
    HAL_GPIO_Init(TOUCH_CS_PORT, &gpio);

    gpio.Mode = GPIO_MODE_INPUT;
    gpio.Pull = GPIO_NOPULL;
    gpio.Pin = TOUCH_DOUT_PIN;
    HAL_GPIO_Init(TOUCH_DOUT_PORT, &gpio);
    gpio.Pull = GPIO_PULLUP;
    gpio.Pin = TOUCH_PEN_PIN;
    HAL_GPIO_Init(TOUCH_PEN_PORT, &gpio);

    TCS_SET();
    TCLK_CLR();
    TDIN_CLR();

    /* 丢掉上电后第一次转换。 */
    (void)tp_read_xy2(&x, &y);

    s_touch.x = 0xFFFFU;
    s_touch.y = 0xFFFFU;
    s_touch.raw_x = 0U;
    s_touch.raw_y = 0U;
    s_touch.pressed = 0U;
    s_ready = 1U;
}

/**
  * 函    数：20ms 周期轮询触摸状态，更新全局坐标
  * 参    数：无
  * 返 回 值：无
  */
void Touch_Task(void)
{
    uint16_t rx, ry;
    float fx, fy;

    if ((s_ready == 0U) || (Timer_Expired(&s_poll, 20U) == 0U))
    {
        return;
    }

    if (PEN_DOWN() != 0U)
    {
        if (tp_read_xy2(&rx, &ry) != 0U)
        {
            s_touch.raw_x = rx;
            s_touch.raw_y = ry;
            fx = s_xfac * (float)rx + (float)s_xoff;
            fy = s_yfac * (float)ry + (float)s_yoff;
            s_touch.x = (uint16_t)clamp_f(fx, 0.0f, (float)(TOUCH_W - 1U));
            s_touch.y = (uint16_t)clamp_f(fy, 0.0f, (float)(TOUCH_H - 1U));
            s_touch.pressed = 1U;
        }
        else
        {
            s_touch.pressed = 0U;
        }
    }
    else
    {
        s_touch.pressed = 0U;
        s_touch.x = 0xFFFFU;
        s_touch.y = 0xFFFFU;
        s_touch.raw_x = 0U;
        s_touch.raw_y = 0U;
    }
}

/**
  * 函    数：查询触摸驱动是否已初始化
  * 参    数：无
  * 返 回 值：1=已就绪，0=未初始化
  */
uint8_t Touch_Ready(void)
{
    return s_ready;
}

/**
  * 函    数：立即读一次物理 AD 坐标
  * 参    数：x 输出 X 物理值；y 输出 Y 物理值
  * 返 回 值：1=成功，0=两次采样偏差过大
  */
uint8_t Touch_ScanRaw(uint16_t *x, uint16_t *y)
{
    if (s_ready == 0U)
    {
        return 0U;
    }
    return tp_read_xy2(x, y);
}

/**
  * 函    数：取当前触摸状态快照
  * 参    数：无
  * 返 回 值：只读的触摸状态结构
  */
const touch_point_t *Touch_GetState(void)
{
    return &s_touch;
}

/**
  * 函    数：设置校准系数（缩放 100000 倍，避开浮点格式化）
  * 参    数：xfac_1e5 X 方向比例；xoff X 偏移；yfac_1e5 Y 方向比例；yoff Y 偏移
  * 返 回 值：无
  */
void Touch_SetCal(int32_t xfac_1e5, int16_t xoff, int32_t yfac_1e5, int16_t yoff)
{
    s_xfac = (float)xfac_1e5 / 100000.0f;
    s_xoff = xoff;
    s_yfac = (float)yfac_1e5 / 100000.0f;
    s_yoff = yoff;
}

/**
  * 函    数：读取当前校准系数
  * 参    数：四个输出参数，含义同 Touch_SetCal
  * 返 回 值：无
  */
void Touch_GetCal(int32_t *xfac_1e5, int16_t *xoff, int32_t *yfac_1e5, int16_t *yoff)
{
    *xfac_1e5 = (int32_t)(s_xfac * 100000.0f);
    *xoff = s_xoff;
    *yfac_1e5 = (int32_t)(s_yfac * 100000.0f);
    *yoff = s_yoff;
}
