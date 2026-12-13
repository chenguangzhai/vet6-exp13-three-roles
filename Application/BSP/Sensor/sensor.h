/**
  * 官方实验 13 的 RS485 传感器 + 继电器（UART5 / Modbus RTU 多从站）
  *
  * 官方依据：
  *   节点工程 HARDWARE/SENSOR/sensor.c —— 6 条传感器读命令 + 温湿度解析
  *   网关工程 HARDWARE/SENSOR/sensor.c —— 继电器 DI/DO 读、COM0~COM3 写
  *
  * 官方命令表（逐字节照抄，含 CRC）：
  *   温湿度  01 03 00 00 00 02 C4 0B
  *   光照    02 03 00 02 00 02 65 F8      （默认关，见下方宏）
  *   CO2     03 03 00 02 00 01 24 28
  *   O2      04 03 00 02 00 01 25 9F
  *   气压    05 03 00 00 00 01 85 8E
  *   PM2.5   06 03 00 02 00 02 64 7C
  *   继电器 DI 01 03 01 2C 00 04 …
  *   继电器 DO 01 03 01 4C 00 04 …
  *   继电器 COM0 开 01 10 01 4C 00 01 02 00 01 79 5C
  *   继电器 COM0 关 01 10 01 4C 00 01 02 00 00 B8 9C
  *
  * 温湿度解析（官方 sensor.c:233-235）：
  *   湿度 = ((data[0]<<8)|data[1]) / 10.0f
  *   温度 = (int16_t)((data[2]<<8)|data[3]) / 10.0f   ← 必须按有符号扩，负温才对
  *
  * 与官方的区别：
  *   官方每个传感器都是「发帧 → delay_ms(300) 死等 → 解析」，这里全部交给
  *   Modbus_Poll() 的非阻塞状态机，本模块只注册设备表项、在回调里解析。
  */
#ifndef __SENSOR_H
#define __SENSOR_H

#include <stdint.h>
#include <stdbool.h>
#include "role.h"   /* 只为 APP_ROLE_*：决定本节点 485 总线上挂了哪些从站 */

/* ==================== 现场配置 ==================== */

/* 1 = 启用本模块（温湿度 + 继电器）；0 = 编成空函数 */
#define SENSOR_ENABLE           1

/* 可选从站默认全部关闭：单体温湿度 + 继电器是实验 13 的默认现场。
   接上对应变送器后逐个改 1，设备表会自动多出表项。 */
#define SENSOR_EN_LIGHT_RS485   0   /* 从站 2，寄存器 0x0002，2 个 */
#define SENSOR_EN_CO2           0   /* 从站 3，寄存器 0x0002，1 个 */
#define SENSOR_EN_O2            0   /* 从站 4，寄存器 0x0002，1 个（/10） */
#define SENSOR_EN_PRESS         0   /* 从站 5，寄存器 0x0000，1 个（/10） */
#define SENSOR_EN_PM            0   /* 从站 6，寄存器 0x0002，2 个 */

/* ---- 本节点这条 485 总线上实际挂了哪些从站（2026-12-13 加）----
   官方手册分工：节点 1 挂温湿度、节点 2 挂步进电机（0xFA 私有协议，不走 Modbus）、
   节点 3（网关）挂继电器/远程 IO。所以每个节点这条总线上只有一个 Modbus 从站，
   不挂的那个不要轮询——否则每秒发一帧没人应答，白等一次超时，还会把总线占住。
   实现方式：没挂的从站照样注册进设备表，但 enabled=false，Modbus_Poll() 直接跳过。

   现场接线和手册不一致时（例如网关上也接了温湿度），编译时覆盖即可，不用改代码：
       -DSENSOR_EN_AIR_ON_NODE=1     或   -DSENSOR_EN_RELAY_ON_NODE=1
   两头都接的场合还得注意两条从站都是 0x01：同一总线不能重地址，见 MEMORY 里的
   「地址唯一」结论。 */
#ifndef SENSOR_EN_AIR_ON_NODE
#if (APP_ROLE_NODE2 + APP_ROLE_GATEWAY) != 0
#define SENSOR_EN_AIR_ON_NODE   0   /* 电机节点/网关：这条总线上没有温湿度 */
#else
#define SENSOR_EN_AIR_ON_NODE   1   /* 采集节点：温湿度 0x01 */
#endif
#endif

#ifndef SENSOR_EN_RELAY_ON_NODE
#if APP_ROLE_GATEWAY
#define SENSOR_EN_RELAY_ON_NODE 1   /* 网关：远程 IO / 继电器 0x01 */
#else
#define SENSOR_EN_RELAY_ON_NODE 0   /* 采集节点/电机节点：这条总线上没有继电器 */
#endif
#endif

/* 各从站地址（官方节点版与网关版不一致时的统一口径，见方案 §12.1） */
#define SENSOR_ADDR_AIR         0x01U
#define SENSOR_ADDR_LIGHT       0x02U
#define SENSOR_ADDR_CO2         0x03U
#define SENSOR_ADDR_O2          0x04U
#define SENSOR_ADDR_PRESS       0x05U
#define SENSOR_ADDR_PM          0x06U

/* 继电器从站地址：早期官方节点版 sensor.c 写 0x07；2026-12-13 核对现行实验指导书
   （实验 4，p47-49）确认远程 IO 从站地址就是 0x01，与本工程默认值一致。
   实机仍建议用 CLI `relay di` / `relay do` 读一次确认模块拨码。 */
#define RELAY_ADDR              0x01U
#define RELAY_REG_DI            0x012CU
#define RELAY_REG_DO            0x014CU
#define RELAY_CH_NUM            4U

/* 轮询周期 */
#define SENSOR_POLL_MS          1000U   /* 温湿度：官方 5s 上报，1s 读一次足够 */
#define SENSOR_POLL_OPT_MS      2000U   /* 可选从站 */
#define RELAY_POLL_MS           1000U

/* ==================== 数据结构 ==================== */

/* valid_mask 位定义：区分「读到 0」和「没读到」 */
#define SENSOR_VALID_AIR        0x01U
#define SENSOR_VALID_LIGHT      0x02U
#define SENSOR_VALID_SMOKE      0x04U
#define SENSOR_VALID_CO2        0x08U
#define SENSOR_VALID_O2         0x10U
#define SENSOR_VALID_PRESS      0x20U
#define SENSOR_VALID_PM         0x40U
#define SENSOR_VALID_RELAY      0x80U

typedef struct
{
    float    temp_c;        /* ℃ */
    float    humi_pct;      /* %RH */
    uint32_t lux;           /* lx，0~200000（PC0 模拟量） */
    uint16_t smoke_ppm;     /* ppm，0~10000（PC1 模拟量） */
    uint16_t co2_ppm;       /* ppm */
    float    o2_pct;        /* % */
    float    pressure;      /* hPa（官方 /10） */
    uint16_t pm25;          /* µg/m³ */
    uint16_t pm10;          /* µg/m³ */
    uint32_t timestamp_ms;  /* 最近一次刷新时刻 */
    uint8_t  valid_mask;
} sensor_data_t;

/* ==================== 接口 ==================== */

/**
  * 函    数：初始化（往 Modbus 主站注册设备表项，读继电器 DI/DO）
  * 说    明：必须在 Modbus_Init() 之后调用。
  */
void Sensor_Init(void);

/**
  * 函    数：周期任务（主循环调用）：把 ADC 光照/烟雾同步进数据模型
  */
void Sensor_Task(void);

/**
  * 函    数：当前传感器数据（只读指针；读取失败时保留上一次好值）
  */
const sensor_data_t *Sensor_Data(void);

/* ---- 继电器 ---- */

/**
  * 函    数：提交「读 DI」事务（非阻塞，结果在回调里更新缓存）
  */
bool Sensor_RelayReadDI(void);

/**
  * 函    数：提交「读 DO」事务
  */
bool Sensor_RelayReadDO(void);

/**
  * 函    数：写 COM 通道（0~3），非阻塞提交
  */
bool Sensor_RelayWrite(uint8_t com, bool on);

/**
  * 函    数：一次写四路（bit0=COM0 …）
  */
bool Sensor_RelayWriteMask(uint8_t mask);

/**
  * 函    数：最近读回的 DI/DO 状态（bit0=COM0…，1=闭合）
  */
uint16_t Sensor_RelayDI(void);
uint16_t Sensor_RelayDO(void);
bool     Sensor_RelayValid(void);

/**
  * 函    数：自检：6 条传感器读帧 + 继电器 DI/DO 读帧 + COM0 写帧逐字节比对
  * 返 回 值：0 = 全过；非 0 = 第几项失败（编号见 sensor.c）
  */
int Sensor_SelfTest(void);

#endif /* __SENSOR_H */
