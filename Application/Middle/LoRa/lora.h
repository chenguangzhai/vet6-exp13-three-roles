/**
  * LoRa 上报层：E22-400T22D 透传 + 自定义 ASCII 帧
  *
  * ================== 接线（ZET6 这一侧）==================
  *   USART1 (PA9=TX / PA10=RX) 9600 8N1 ←→ E22 的 RXD / TXD
  *   E22 的 M0、M1 都接 GND（模式 0 = 透传），AUX 悬空
  *   E22 的 VCC 给 3.3V（22dBm 型号建议 ≥3.3V，且串口电平就是 3.3V）
  *   ⚠ 2026-12-11 起 USART1 先借给 ML307C（4G）验收，本模块线要拔掉；
  *     验收后 LoRa 改挂 UART5(PC12/PD2)，见 LORA_ENABLE 处注释。
  *
  *   为什么挑 USART1：赛板原理图上 USART1 就是给 WiFi / ZigBee / LoRa 这类
  *   无线模块留的口，USART2(PA2/PA3) 是 CH340G 日志口，UART4 给了 485 传感器。
  *   三口各就各位，谁都不抢谁。
  *
  * ================== 为什么用 ASCII 而不是二进制 ==================
  *   E22 空口自带 FEC + CRC，出错整包丢弃，不会把错数据交上来，
  *   所以应用层不必再叠一层 CRC —— 叠了只是让 PC 端串口助手更难写。
  *   串口助手里直接能看懂 $D,17,26.8,45.1,1234 这样的行，现场排查最快。
  *
  *   代价是字节多：2.4kbps 空速下约 300 字节/秒，一帧 30 字节约 100ms 空中时间。
  *   所以上报周期定 2s，别贪快。
  *
 * ================== 帧格式（v1，2026-12-10 定稿）==================
 *   上行（板 → 4G 节点 / PC）
 *     $D,<ver>,<id>,<seq>,<t>,<h>,<lux>,<mv>,<flags>\r\n
 *       例：$D,1,7,42,26.83,45.12,176209,1606,3
 *       ver 固定 1；id 取 Flash 参数 device_id；seq 0~255 看丢包；
 *       t/h 两位小数（-5.06 表示 -5.06℃）；lux 0 = 未接；
 *       mv 旋钮电压；flags bit0 温湿有效 / bit1 光照有效 /
 *       bit2 有卡在场 / bit3 有采集错误。
 *   下行（PC / 4G 节点 → 板）
 *     $PING\r\n                     → 板回 $P,<seq>\r\n
 *   兼容：旧的 4 段格式 $D,<seq>,<t>,<h>,<mv> 由**接收端**按逗号数区分，
 *         发送端一律发 v1。详见知识库「LoRa 节点帧协议 v1 定稿」。
 */
#ifndef __LORA_H
#define __LORA_H

#include <stdint.h>
#include "uart_app.h"
#include "modbus_rtu.h"

/* ==================== 现场配置（进场只改这一段）==================== */

/* 1 = 启用；0 = 整个 LoRa 层编成空函数，整段编掉
   2026-12-09 21:38 曾置 0（专注 LCD、让日志干净）；
   2026-12-10 17:55 改回 1：要验帧协议 v1 的实际收发。
   2026-12-11 20:35 又置 0：USART1(PA9/PA10) 让给 ML307C 4G 模块做验收，
   LoRa 模块线先拔掉（别和 4G 抢同一个串口）。4G 验收通过后把 LoRa 挪到
   UART5(PC12/PD2)，再把这里改回 1、同时改 LORA_UART_CH，main.c 不用动。 */
#define LORA_ENABLE        0

/* 挂哪个串口。UART_LORA = USART3(PD8/PD9)，115200（例程 10 与引脚表一致） */
#define LORA_UART_CH       UART_LORA

#define LORA_REPORT_MS     2000U    /* 上报周期；2.4k 空速下 2s 很宽松 */
#define LORA_TX_GAP_MS     300U     /* 两帧最小间隔，防止模块内部缓冲堆积 */
#define LORA_TX_LINE_MAX   96U      /* 单帧最大长度（含 \r\n） */
#define LORA_RX_LINE_MAX   96U      /* 单行最大长度，超了整行丢弃 */

/* 1 = 往日志口打收发的每一行；定版前改 0。
   日志口是 USART2(115200)，和 LoRa 口是两路，不会互相干扰。 */
#define LORA_LOG_EN        1

/**
  * 函    数：LoRa 层初始化
  * 参    数：无
  * 返 回 值：无
  * 注    意：不碰硬件，只清状态和清一次接收缓冲。
  *           必须在 Uart_Init() 之后调用（依赖串口层已绑定 USART1）。
  */
void LoRa_Init(void);

/**
  * 函    数：LoRa 主循环轮询
  * 参    数：无
  * 返 回 值：无
  * 注    意：非阻塞。做两件事：
  *           1) 把收到的字节攒成行，认 $PING 并回 $P,<seq>；
  *           2) 每 LORA_REPORT_MS 取一次 Modbus 数据 + 旋钮电压，组 $D 帧发出。
  *           没采到有效数据时**照发**，靠 flags 的 bit0 说明无效
  *           —— 否则对面分不清「没采到」和「设备没上电」。
  */
void LoRa_Task(void);

/**
  * 函    数：原样发一行（自动补 \r\n）
  * 参    数：s 要发的字符串，不需要自己带换行
  * 返 回 值：1 = 已发出，0 = 参数非法
  */
uint8_t LoRa_SendLine(const char *s);

/**
  * 函    数：把一包传感器数据组帧并发出
  * 参    数：mb Modbus 采集结果；mv 旋钮电压毫伏
  * 返 回 值：1 = 已发出，0 = 参数非法/组帧失败
  * 注    意：数值格式化不用 %f（newlib-nano 打浮点又慢又费 flash），
  *           内部按整数拆位拼串。
  */
uint8_t LoRa_ReportSensor(const mb_data_t *mb, uint16_t mv);

/**
  * 函    数：取累计发送帧数
  * 参    数：无
  * 返 回 值：成功发出的帧数，含 PONG 应答
  */
uint32_t LoRa_TxCount(void);

/**
  * 函    数：取累计收到的行数
  * 参    数：无
  * 返 回 值：收到并处理的完整行数
  */
uint32_t LoRa_RxCount(void);

#endif
