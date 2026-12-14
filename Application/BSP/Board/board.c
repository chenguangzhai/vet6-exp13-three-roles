#include "board.h"
#include <stddef.h>         /* NULL */
#include <stdio.h>          /* snprintf，Board_FmtFixed1 用 */
#include "stm32f1xx_hal.h"
#include "main.h" 

/* 看门狗：只有 CubeMX 生成 iwdg.c/h 之后才编进来。
   用 __has_include 探测，好处是"还没 Generate Code"时也能编译通过（空函数），
   不会因为少了 iwdg.h 就让整个工程挂掉。 */
#if defined(__has_include)
#  if __has_include("iwdg.h")
#    include "iwdg.h"
#    define BOARD_HAS_IWDG   1
#  endif
#endif
#ifndef BOARD_HAS_IWDG
#  define BOARD_HAS_IWDG     0
#endif

typedef struct
{
  GPIO_TypeDef *GPIOx;
  uint16_t GPIO_Pin;
  GPIO_PinState Effective_level;  //有效点平
} BoardPort_OUTPUT_t;

static BoardPort_OUTPUT_t s_outport[Board_OUTPUT_CH_NUM] ={
  {LED1_GPIO_Port, LED1_Pin, 0},       /* LED1 PE13，低电平亮 */
  {LED2_GPIO_Port, LED2_Pin, 0},       /* LED2 PE14 */
  {LED3_GPIO_Port, LED3_Pin, 0},       /* LED3 PE15 */
  {BEEP_GPIO_Port, BEEP_Pin, 1},       /* BEEP PC9，1 = 响（高电平驱动，例程 02 beep.h） */
  {WD_FEED_GPIO_Port, WD_FEED_Pin, 1}  /* TPL5010 DONE PA8，1 = 喂狗高脉冲 */
};

typedef struct
{
  GPIO_TypeDef *GPIOx;
  uint16_t GPIO_Pin;
  GPIO_PinState Default_level;  /* 空闲电平：按键上拉为高，按下接地为低 */
} BoardPort_INPUT_t;

/* 按键表：VET6 两键 KEY1=PC3、KEY2=PC13，内部下拉、按下接 VCC -> 空闲 RESET、按下 SET
   （例程 03 key.c 用 GPIO_Mode_IPD 且 KEYx==1 判按下，与本表一致）。
   纪律：数组下标即键号——第 0 行就是 KEY_1(Key.h 的 0)，依此类推，编号必须 0~1 连续。
   换键位只改对应行的引脚；新增输入一律追加到末尾，不许插进 0~1 中间。 */
static BoardPort_INPUT_t s_inport[Board_INPUT_CH_NUM] ={
  {KEY1_GPIO_Port, KEY1_Pin, GPIO_PIN_RESET}, /* KEY1 = PC3 */
  {KEY2_GPIO_Port, KEY2_Pin, GPIO_PIN_RESET}  /* KEY2 = PC13 */
};

/**
  * 函    数：设置指定GPIO电平
  * 参    数：ch 要设置的通道
  * 参    数：on 1 = 启动，0 = 关闭
  * 返 回 值：无
  * 注    意：这个函数操纵的引脚需要在结构体数组中定义
  */
void Board_GPIO_WritePin(Board_OUTPUT_ch_t ch, bool on)
{
  uint8_t active;
	if(ch >= Board_OUTPUT_CH_NUM)
	{
		return;
	}
  active = s_outport[ch].Effective_level == 1? 1: 0;
	HAL_GPIO_WritePin(s_outport[ch].GPIOx, s_outport[ch].GPIO_Pin, (on == active) ? GPIO_PIN_SET : GPIO_PIN_RESET);
}

/**
  * 函    数：翻转指定GPIO电平
  * 参    数：ch 要翻转的通道
  * 返 回 值：无
  * 注    意：这个函数操纵的引脚需要在结构体数组中定义
  */
void Board_GPIO_Toggle(Board_OUTPUT_ch_t ch)
{
	if(ch >= Board_OUTPUT_CH_NUM)
	{
		return;
	}
	HAL_GPIO_TogglePin(s_outport[ch].GPIOx, s_outport[ch].GPIO_Pin);
}

/**
  * 函    数：按通道号读取对应引脚电平
  * 参    数：ch 输入通道号（0~1 对应两个按键）
  * 返 回 值：引脚电平；越界返回空闲电平（视作没按下）
  * 注    意：直接用 ch 当数组下标——下标即键号。原实现越界时反而去索引
  *           s_inport[ch]（必崩），这里改为先判越界再读。
  */
GPIO_PinState Board_GPIO_ReadPin(Board_INPUT_ch_t ch)
{
	if(ch >= Board_INPUT_CH_NUM)
	{
		return GPIO_PIN_SET;   /* 空闲电平：越界视作「没按下」，不碰数组 */
	}
	return HAL_GPIO_ReadPin(s_inport[ch].GPIOx, s_inport[ch].GPIO_Pin);
}

/* DWT 只初始化一次。不复位也不会错，只是第一次调用多跑几条指令 */
static uint8_t s_dwt_ready;

/**
  * 函    数：按 CPU 周期数空转等待
  * 参    数：cycles 要等的周期数
  * 返 回 值：无
  * 注    意：用无符号减法比较，CYCCNT 回绕（约 59 秒 @72MHz）也不会死循环。
  */
static void Delay_Cycles(uint32_t cycles)
{
	uint32_t start = DWT->CYCCNT;

	while((DWT->CYCCNT - start) < cycles)
	{
	}
}

/**
  * 函    数：使能 DWT 周期计数器
  * 参    数：无
  * 返 回 值：无
  * 注    意：DWT 属于内核调试组件，不需要 CubeMX 配外设、不占引脚。
  *           必须先置 DEMCR.TRCENA 才能给 CYCCNT 计数。
  */
static void DWT_EnsureReady(void)
{
	if(s_dwt_ready != 0U)
	{
		return;
	}
	CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;
	DWT->CYCCNT = 0;
	DWT->CTRL |= DWT_CTRL_CYCCNTENA_Msk;
	s_dwt_ready = 1U;
}

/**
  * 函    数：读取开机以来的毫秒数
  * 参    数：无
  * 返 回 值：毫秒计数
  * 注    意：现在直接取 HAL 的 SysTick 计数（HAL_Init 里配成 1ms）。
  *           约 49.7 天回绕一次，所以调用方一律用「当前 - 上次 >= 间隔」的差值法，
  *           不能用「计数等于某值」来判断。
  *           以后要把节拍源换掉（比如自己开定时器），只改这一个函数。
  */
uint32_t Board_Millis(void)
{
	return HAL_GetTick();
}

/**
  * 函    数：微秒级延时
  * 参    数：us 要延时的微秒数
  * 返 回 值：无
  * 注    意：按 1000us 分段，避免 cycles 在 32 位里溢出。
  *           这是忙等，CPU 全程占着；只适合几十微秒到几毫秒的短延时
  *           （单总线器件时序、复位脉冲这类）。
  */
void Delay_Us(uint32_t us)
{
	const uint32_t cycles_per_us = SystemCoreClock / 1000000U;

	DWT_EnsureReady();

	while(us > 0U)
	{
		uint32_t chunk = (us > 1000U) ? 1000U : us;

		Delay_Cycles(chunk * cycles_per_us);
		us -= chunk;
	}
}

/**
  * 函    数：毫秒级延时
  * 参    数：ms 要延时的毫秒数
  * 返 回 值：无
  * 注    意：没有直接调 HAL_Delay，而是走 Delay_Us，两个原因：
  *           1. HAL_Delay 靠 SysTick 中断推进，中断被关了或进了中断里就永远等不到；
  *              DWT 版本不依赖中断，任何上下文都能用。
  *           2. 精度统一，不会出现「Ms 准、Us 也准，但两者的基准不同」。
  */
void Delay_Ms(uint32_t ms)
{
	while(ms > 0U)
	{
		uint32_t chunk = (ms > 10U) ? 10U : ms;

		Delay_Us(chunk * 1000U);
		ms -= chunk;
	}
}

/**
  * 函    数：把定时基准重置到当前时刻
  * 参    数：last 时间基准变量（必须是 static 或结构体成员，函数内部不保存状态）
  * 返 回 值：无
  * 注    意：启动瞬间、状态切换时调一次，让下一个周期从此刻重新算。
  */
void Timer_Reset(uint32_t *last)
{
	if(last == NULL)
	{
		return;
	}
	*last = Board_Millis();
}

/**
  * 函    数：周期定时是否到点，到点后自动推进基准
  * 参    数：last   时间基准变量
  * 参    数：period 周期，毫秒
  * 返 回 值：1 到点（该执行了），0 还没到
  * 注    意：基准取「当前时刻」而不是「上次 + period」，所以主循环卡一下也不会
  *           补触发好几次（对上报来说，一次发好几条比晚一点更糟）。
  *           代价是长期有几十毫秒级漂移，本项目不需要精确定时。
  *           回绕安全：用的是无符号减法，Board_Millis 约 49.7 天绕一次也不受影响。
  */
uint8_t Timer_Expired(uint32_t *last, uint32_t period)
{
	uint32_t now;

	if(last == NULL)
	{
		return 0U;
	}

	now = Board_Millis();
	if((now - *last) < period)
	{
		return 0U;
	}

	*last = now;
	return 1U;
}

/**
  * 函    数：判断距基准是否已超过 timeout，不改动基准
  * 参    数：last    时间基准变量
  * 参    数：timeout 超时时间，毫秒
  * 返 回 值：1 已超时，0 还在等
  * 注    意：给「等某个回应」用（CONNACK、心跳、AT 指令返回）。
  *           基准什么时候重置由调用方决定 —— 收到响应后要重新计时，
  *           不能由这个函数代劳，否则「等到了」和「等超时了」会混在一起。
  */
uint8_t Timer_Timeout(uint32_t *last, uint32_t timeout)
{
	if(last == NULL)
	{
		return 0U;
	}
	return ((Board_Millis() - *last) >= timeout) ? 1U : 0U;
}

/**
  * 函    数：喂一次看门狗（主循环末尾每圈调一次）
  * 参    数：无
  * 返 回 值：无
  * 注    意：新板是 TPL5010 外部看门狗，PA8 发 10us 高脉冲到 DONE。
  *           周期若为 1s，主循环里任何 >1s 的阻塞都会复位；Flash 擦写 20~40ms 安全。
  *           若将来生成 iwdg.c，则同时刷新 IWDG。
  */
void Board_Watchdog_Feed(void)
{
#if BOARD_HAS_IWDG
	(void)HAL_IWDG_Refresh(&hiwdg);
#else
	/* TPL5010：DONE 脚一个 >=100ns 的高脉冲即可，10us 留余量 */
	Board_GPIO_WritePin(WD_FEED, true);
	Delay_Us(10U);
	Board_GPIO_WritePin(WD_FEED, false);
#endif
}

/**
  * 函    数：把浮点量格式化成 1 位小数（nano 库的替代品）
  * 参    数：dst 输出缓冲（至少 8 字节才放得下 -1234.5）
  * 参    数：cap 缓冲容量，含结尾 '\0'
  * 参    数：v   数值
  * 返 回 值：无
  * 注    意：先乘 10 再四舍五入成整数，最后按 "%ld.%ld" 拆位。
  *           不用 printf 的 %f：newlib-nano 未编浮点格式化，会输出空串。
  *           也不用 lroundf：省掉 libm 依赖，浮点转整数走 libgcc 软浮点即可。
  *           NaN/Inf 这种异常值打印成 "--"，避免整数转换的未定义行为。
  */
void Board_FmtFixed1(char *dst, uint16_t cap, float v)
{
	int32_t m;
	int32_t a;

	if((dst == NULL) || (cap < 3U))
	{
		return;
	}
	if(v != v)          /* NaN */
	{
		(void)snprintf(dst, (size_t)cap, "%s", "--");
		return;
	}
	if((v > 3200000.0f) || (v < -3200000.0f))   /* 超出 int32/10 的量程 */
	{
		(void)snprintf(dst, (size_t)cap, "%s", "--");
		return;
	}

	m = (int32_t)((v >= 0.0f) ? (v * 10.0f + 0.5f) : (v * 10.0f - 0.5f));
	a = (m < 0) ? -m : m;
	(void)snprintf(dst, (size_t)cap, "%s%ld.%ld",
	               (m < 0) ? "-" : "", (long)(a / 10), (long)(a % 10));
}
