#include "uart_app.h"
#include "usart.h"
#include <stdarg.h>
#include <stdio.h>
#include <string.h>


/* 环形取模用 & (SIZE-1) 代替 %，所以长度必须是 2 的幂，这里编译期就拦住 */
#if ((UART_RX_BUF_SIZE & (UART_RX_BUF_SIZE - 1)) != 0)
#error "UART_RX_BUF_SIZE 必须是 2 的幂，否则环形下标会算错"
#endif

/* 一个串口对应一份，全部静态分配，不碰堆 */
typedef struct
{
	UART_HandleTypeDef *huart;					/* 对应的串口句柄 */
	uint8_t  buf[UART_RX_BUF_SIZE];				/* 环形缓冲（DMA 或 IT 写入） */
	volatile uint32_t wr_total;					/* 累计写入字节数（单调递增） */
	volatile uint32_t last_pos;					/* 上次 DMA 回调时的位置 */
	uint32_t rd_total;							/* 业务累计读取字节数（单调递增） */
	uint32_t echo_total;						/* 回显专用读游标：与 rd_total 分开，回显才不会吞掉业务要读的数据 */
	volatile uint8_t  idle_flag;				/* 收到一帧（IDLE 或一个 IT 字节） */
	volatile uint32_t overflow;					/* 数据被覆盖的次数 */
	uint8_t  inited;							/* 这一格是否已被占用 */
	uint8_t  it_mode;							/* 1 = UART5 用逐字节中断收，0 = DMA 环形收 */
	uint8_t  it_byte;							/* IT 模式的单字节落点 */
} UartPort_t;

static UartPort_t s_port[UART_CH_NUM];
static UART_HandleTypeDef *const s_huart[UART_CH_NUM] =
{
	[UART_Debug] = &huart1,
	[UART_4G]    = &huart4,
	[UART_RS485] = &huart5,
	[UART_LORA]  = &huart3,
	[UART_WIFI]  = &huart2,
};

/* 该通道要不要启动接收。
   注意：这两行是「谁能收」的总开关。收不到数据时，
   先确认这里是不是 1，再去查 DMA/中断和 NVIC —— 顺序反了会白花半小时。 */
static const uint8_t s_rx_en[UART_CH_NUM] =
{
	[UART_Debug] = 1,      /* 1 = 日志口也收：串口命令台(Cli)靠它收行 */
	[UART_4G]    = 1,
	[UART_RS485] = 1,
	[UART_LORA]  = 1,
	[UART_WIFI]  = 1,
};

int _write(int file, char *ptr, int len)
{
    HAL_UART_Transmit(UART_DEBUG, (uint8_t *)ptr, len, 0xffff);
    return len;
}

/**
  * 函    数：通道号转端口表项
  * 参    数：ch 逻辑通道
  * 返 回 值：端口指针，通道号越界返回 NULL
  */
static UartPort_t *Uart_At(uart_ch_t ch)
{
	if((ch < 0) || (ch >= UART_CH_NUM))
	{
		return NULL;
	}
	return &s_port[ch];
}

/**
  * 函    数：按句柄找到对应的端口
  * 参    数：huart 串口句柄
  * 返 回 值：端口指针，没注册过返回 NULL
  * 注    意：只给中断回调（拿到的就是 huart）用，对外接口一律走 Uart_At()。
  */
static UartPort_t *Uart_Find(UART_HandleTypeDef *huart)
{
	int i;

	if(huart == NULL)
	{
		return NULL;
	}
	for(i = 0; i < UART_CH_NUM; i++)
	{
		if(s_port[i].inited && (s_port[i].huart == huart))
		{
			return &s_port[i];
		}
	}
	return NULL;
}

/**
  * 函    数：把计数器归零并重新挂接收
  * 参    数：p 端口指针
  * 返 回 值：UART_OK / UART_ERR_STATE
  * 注    意：DMA 模式用 ReceiveToIdle_DMA；UART5 没有可用 DMA，用逐字节 IT。
  *           DMA 重启后实际从 p->buf[0] 写，所以三个计数器必须一起归零；
  *           只清一部分会让读写下标永久错开。
  */
static int8_t Uart_RecvRestart(UartPort_t *p)
{
	if(p == NULL)
	{
		return UART_ERR_PARAM;
	}

	if(p->huart->RxState != HAL_UART_STATE_READY)
	{
		HAL_UART_AbortReceive(p->huart);
	}

	p->wr_total  = 0;
	p->rd_total  = 0;
	p->echo_total = 0;
	p->last_pos  = 0;
	p->idle_flag = 0;

	if(p->it_mode)
	{
		if(HAL_UART_Receive_IT(p->huart, &p->it_byte, 1) != HAL_OK)
		{
			HAL_UART_AbortReceive(p->huart);
			p->wr_total  = 0;
			p->rd_total  = 0;
			p->echo_total = 0;
			p->last_pos  = 0;
			p->idle_flag = 0;
			if(HAL_UART_Receive_IT(p->huart, &p->it_byte, 1) != HAL_OK)
			{
				return UART_ERR_STATE;
			}
		}
		return UART_OK;
	}

	if(HAL_UARTEx_ReceiveToIdle_DMA(p->huart, p->buf, UART_RX_BUF_SIZE) != HAL_OK)
	{
		/* 出错恢复时，HAL 可能还在异步中止 DMA 通道，第一次会返回 HAL_BUSY。
		   这里做一次阻塞式中止再重试，否则这个串口就再也收不到东西了。 */
		HAL_UART_AbortReceive(p->huart);

		p->wr_total  = 0;
		p->rd_total  = 0;
		p->echo_total = 0;
		p->last_pos  = 0;
		p->idle_flag = 0;

		if(HAL_UARTEx_ReceiveToIdle_DMA(p->huart, p->buf, UART_RX_BUF_SIZE) != HAL_OK)
		{
			return UART_ERR_STATE;
		}
	}
	return UART_OK;
}

/**
  * 函    数：绑定所有通道并启动接收
  * 参    数：无
  * 返 回 值：UART_OK 成功，其它见头文件里的错误码
  * 注    意：重复调用是安全的，已注册的通道直接跳过、不会清掉未读数据。
  *           哪些通道需要接收由 s_rx_en[] 决定。
  */
int8_t Uart_Init(void)
{
	int8_t  ret;
	int     i;

	for(i = 0; i < UART_CH_NUM; i++)
	{
		UartPort_t *p = &s_port[i];

		if(s_huart[i] == NULL)
		{
			continue;
		}
		if(p->inited)
		{
			continue;
		}

		memset(p, 0, sizeof(UartPort_t));
		p->huart   = s_huart[i];
		p->it_mode = (i == UART_RS485) ? 1U : 0U;	/* UART5 走 IT，其余走 DMA */
		p->inited  = 1;

		if(s_rx_en[i])
		{
			ret = Uart_RecvRestart(p);
			if(ret != UART_OK)
			{
				p->inited = 0;
				return ret;
			}
		}
	}
	return UART_OK;
}

/**
  * 函    数：注销一个通道，停止接收并释放表项
  * 参    数：ch 逻辑通道
  * 返 回 值：无
  */
void Uart_DeInit(uart_ch_t ch)
{
	UartPort_t *p = Uart_At(ch);

	if(p == NULL)
	{
		return;
	}

	if(s_rx_en[ch])
	{
		HAL_UART_AbortReceive(p->huart);
	}
	memset(p, 0, sizeof(UartPort_t));
}

/**
  * 函    数：查询缓冲里还有多少字节没读
  * 参    数：ch 逻辑通道
  * 返 回 值：可读字节数，0 表示没数据
  */
uint16_t Uart_Available(uart_ch_t ch)
{
	UartPort_t *p = Uart_At(ch);
	uint32_t avail;

	if(p == NULL)
	{
		return 0;
	}

	avail = p->wr_total - p->rd_total;
	if(avail > UART_RX_BUF_SIZE)
	{
		avail = UART_RX_BUF_SIZE;		/* 防御：理论上不会到这，除非溢出处理失效 */
	}
	return (uint16_t)avail;
}

/**
  * 函    数：从缓冲里取最多 len 个字节，取多少算多少
  * 参    数：ch   逻辑通道
  * 参    数：buf  取到的数据存放处
  * 参    数：len  最多取多少字节
  * 返 回 值：实际取到的字节数，0 表示没数据
  * 注    意：这是给「字节流」用的接口。MQTT 这类协议要几个字节就取几个，
  *           不用关心报文边界在哪。
  */
uint16_t Uart_Read(uart_ch_t ch, uint8_t *buf, uint16_t len)
{
	UartPort_t *p = Uart_At(ch);
	uint32_t avail;
	uint32_t rd;
	uint32_t i;

	if((p == NULL) || (buf == NULL) || (len == 0))
	{
		return 0;
	}

	avail = p->wr_total - p->rd_total;
	if(avail > UART_RX_BUF_SIZE)
	{
		avail = UART_RX_BUF_SIZE;
	}
	if(avail > len)
	{
		avail = len;
	}
	if(avail == 0)
	{
		return 0;
	}

	rd = p->rd_total;
	for(i = 0; i < avail; i++)
	{
		buf[i] = p->buf[(rd + i) & (UART_RX_BUF_SIZE - 1)];
	}
	p->rd_total = rd + avail;
	p->idle_flag = 0;			/* 这一帧已经交给应用层了，帧标志作废 */

#if UART_ECHO_DEBUG
	/* 打的是实际取到的 avail 个字节，不是调用方给的 len。 */
	Printf("[RX", buf, (uint16_t)avail);
#endif

	return (uint16_t)avail;
}

/**
  * 函    数：查询这一帧收完了没有，立即返回，不阻塞
  * 参    数：ch 逻辑通道
  * 返 回 值：1 有新的一帧可取，0 还没收完或串口没注册
  * 注    意：这个函数只读不清，真正的清除在 Uart_Read() 里做。
  *           所以「看到 1」和「取走」之间不会丢帧。
  */
uint8_t Uart_FrameReady(uart_ch_t ch)
{
	UartPort_t *p = Uart_At(ch);

	return ((p != NULL) && (p->idle_flag != 0)) ? 1 : 0;
}

/**
  * 函    数：丢弃缓冲里还没读的数据
  * 参    数：ch 逻辑通道
  * 返 回 值：无
  * 注    意：读指针直接追平写指针，不清缓冲内容。接收一直在写，
  *           清内容没有意义，反而可能抹掉刚进来的新数据。
  */
void Uart_FlushRx(uart_ch_t ch)
{
	UartPort_t *p = Uart_At(ch);

	if(p == NULL)
	{
		return;
	}

	p->rd_total  = p->wr_total;
	p->idle_flag = 0;
}

/**
  * 函    数：查询数据被覆盖的次数
  * 参    数：ch 逻辑通道
  * 返 回 值：溢出次数，0 表示从没丢过数据
  * 注    意：这个值非 0 就说明主循环读得太慢，缓冲被写满绕圈了。
  */
uint32_t Uart_GetOverflow(uart_ch_t ch)
{
	UartPort_t *p = Uart_At(ch);

	return (p == NULL) ? 0 : p->overflow;
}

/**
  * 函    数：发送一串数据
  * 参    数：ch  逻辑通道
  * 参    数：buf 要发的数据
  * 参    数：len 数据长度
  * 返 回 值：无
  */
void Uart_Write(uart_ch_t ch, const uint8_t *buf, uint16_t len)
{
	UART_HandleTypeDef *huart;
	uint32_t tx_ms;

	if((ch < 0) || (ch >= UART_CH_NUM) || (s_huart[ch] == NULL))
	{
		return;
	}
	if((buf == NULL) || (len == 0))
	{
		return;
	}

	huart = s_huart[ch];

#if UART_ECHO_DEBUG
		printf("[TX", buf, len);
#endif

	/* 超时按字节数折算（最慢波特率 9600 下 1 字节≈1.05ms，取 1ms/字节 + 20ms 余量），
	   上限 500ms：原来固定 UART_TX_TIMEOUT=1000ms 恰好等于 TPL5010 看门狗周期，
	   串口异常就会"卡 1s → 看门狗复位 → 再卡"的死循环。 */
	tx_ms = 20U + (uint32_t)len;
	if(tx_ms > 500U)
	{
		tx_ms = 500U;
	}
	HAL_UART_Transmit(huart, (uint8_t *)buf, len, tx_ms);
}

/**
  * 函    数：自己封装的printf函数，可以指定发到哪个串口
  * 参    数：ch     逻辑通道
  * 参    数：format 格式化字符串
  * 参    数：...    可变的参数列表
  * 返 回 值：无
  */
void Uart_Printf(uart_ch_t ch, const char *format, ...)
{
	char String[100];				//定义字符数组
	va_list arg;					//定义可变参数列表数据类型的变量arg

	if((ch < 0) || (ch >= UART_CH_NUM) || (format == NULL))
	{
		return;
	}

	va_start(arg, format);			//从format开始，接收参数列表到arg变量
	/* 用vsnprintf不用vsprintf：结果超过100字节时会被截断，不会写穿栈 */
	vsnprintf(String, sizeof(String), format, arg);
	va_end(arg);					//结束变量arg

	/* 走 Uart_Write 而不是直接 HAL_UART_Transmit，
	   这样 AT 指令也能自动获得 [TX] 日志，业务层一行都不用改 */
	Uart_Write(ch, (uint8_t *)String, (uint16_t)strlen(String));
}

/**
  * 函    数：把指定串口收到的数据窥视一份搬到日志口，不消费业务的接收缓冲
  * 参    数：ch 要监听的串口通道
  * 返 回 值：本次转发的字节数，0 表示没有新数据
  * 注    意：每轮调一次，不等待数据到达。用独立的 echo_total 游标读环形缓冲，
  *           不碰 rd_total 和 idle_flag——业务层要靠这两个读同一批数据、判帧结束。
  */
uint16_t Uart_EchoPoll(uart_ch_t ch)
{
	uint8_t buf[64];
	UartPort_t *p = Uart_At(ch);
	uint32_t avail;
	uint32_t rd;
	uint16_t n;

	if((p == NULL) || (ch == UART_Debug))
	{
		return 0;
	}

	avail = p->wr_total - p->echo_total;
	if(avail > UART_RX_BUF_SIZE)
	{
		/* 回显比接收慢了整圈：把游标推到仍有效的最旧位置，避免读到被覆盖的新字节 */
		p->echo_total = p->wr_total - UART_RX_BUF_SIZE;
		avail = UART_RX_BUF_SIZE;
	}
	if(avail > sizeof(buf))
	{
		avail = sizeof(buf);
	}
	if(avail == 0U)
	{
		return 0;
	}

	rd = p->echo_total;
	for(n = 0; n < avail; n++)
	{
		buf[n] = p->buf[(rd + n) & (UART_RX_BUF_SIZE - 1)];
	}
	p->echo_total += avail;		/* 只推进回显游标，业务游标 rd_total 保持不动 */

	Uart_Write(UART_Debug, buf, (uint16_t)avail);
	return (uint16_t)avail;
}

/**
  * 函    数：DMA 接收事件回调，IDLE / 半传输 / 传输完成都会进这里
  * 参    数：huart 触发的串口
  * 参    数：Size  当前 DMA 写指针的位置（不是本帧长度）
  * 返 回 值：无
  * 注    意：环形模式下 Size 会在 0..UART_RX_BUF_SIZE 之间循环，
  *           所以用「和上次位置的差值」来累加，而不是直接用 Size。
  */
void HAL_UARTEx_RxEventCallback(UART_HandleTypeDef *huart, uint16_t Size)
{
	UartPort_t *p = Uart_Find(huart);
	uint32_t delta;

	if((p == NULL) || (p->it_mode != 0U))
	{
		return;
	}

	/* 收满整块时 HAL 给的是 BUF_SIZE，归到 0 处理，差值算法才正确 */
	if(Size >= UART_RX_BUF_SIZE)
	{
		Size = 0;
	}

	/* 环形增量：上次位置到当前位置走了多远，&(SIZE-1) 天然处理绕回 */
	delta = ((uint32_t)Size - p->last_pos) & (UART_RX_BUF_SIZE - 1);
	p->wr_total += delta;
	p->last_pos  = (uint32_t)Size;

	/* 任何一次事件都可能带来了新字节，不能只认 IDLE。
	   HAL 的 IDLE 分支在 DMA 剩余数恰好绕回整圈时会直接 return，
	   只认 IDLE 的话，漏掉一次就永久卡在「等帧」上。 */
	if((delta > 0U) || (huart->RxEventType == HAL_UART_RXEVENT_IDLE))
	{
		p->idle_flag = 1;
	}

	/* 写超过读一整圈 = 读得太慢，旧数据已被覆盖，把被压掉的那段丢掉 */
	if((p->wr_total - p->rd_total) > UART_RX_BUF_SIZE)
	{
		p->overflow++;
		p->rd_total = p->wr_total - UART_RX_BUF_SIZE;
	}

	/* 回显游标也要防绕圈 */
	if((p->wr_total - p->echo_total) > UART_RX_BUF_SIZE)
	{
		p->echo_total = p->wr_total - UART_RX_BUF_SIZE;
	}
}

/**
  * 函    数：UART5 逐字节中断接收完成回调
  * 参    数：huart 触发的串口
  * 返 回 值：无
  * 注    意：只处理 it_mode 端口；每收 1 字节写环形缓冲并立刻重挂，
  *           保证下一字节不丢。IDLE 语义在这里等价于「收到 1 字节」。
  */
void HAL_UART_RxCpltCallback(UART_HandleTypeDef *huart)
{
	UartPort_t *p = Uart_Find(huart);

	if((p == NULL) || (p->it_mode == 0U))
	{
		return;
	}

	p->buf[p->wr_total & (UART_RX_BUF_SIZE - 1)] = p->it_byte;
	p->wr_total++;
	p->idle_flag = 1;

	if((p->wr_total - p->rd_total) > UART_RX_BUF_SIZE)
	{
		p->overflow++;
		p->rd_total = p->wr_total - UART_RX_BUF_SIZE;
	}
	if((p->wr_total - p->echo_total) > UART_RX_BUF_SIZE)
	{
		p->echo_total = p->wr_total - UART_RX_BUF_SIZE;
	}

	/* 重挂下一字节；失败再试一次，仍失败就等错误回调/下一轮 Uart_Init 恢复 */
	if(HAL_UART_Receive_IT(p->huart, &p->it_byte, 1) != HAL_OK)
	{
		(void)HAL_UART_Receive_IT(p->huart, &p->it_byte, 1);
	}
}

/**
  * 函    数：串口错误回调，出错后重启接收，不然就再也收不到了
  * 参    数：huart 出错的串口
  * 返 回 值：无
  */
void HAL_UART_ErrorCallback(UART_HandleTypeDef *huart)
{
	UartPort_t *p = Uart_Find(huart);

	if(p == NULL)
	{
		return;
	}

	/* 溢出/帧错/噪声错都会停掉接收，不重启就彻底哑了 */
	Uart_RecvRestart(p);
}
