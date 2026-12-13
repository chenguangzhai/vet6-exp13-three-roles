/**
  * ICM20608 六轴姿态传感器驱动（板载软件 I2C2：PB10=SCL / PB11=SDA）
  *
  * 器件：ICM20608（WHO_AM_I = 0xAF）；寄存器布局基本一致的 ICM20602(0x12)、
  *       MPU6500(0x70) 也放行，实际型号见 Icm_Info()。
  * 地址：0x68（AD0=0）优先，0x69（AD0=1）兜底，Icm_Init() 两个都试。
  *
  * 固定量程（不做运行期切换）：
  *   加速度 ±2g     -> g   = raw * 2.0f / 32768.0f      （16384 LSB/g）
  *   陀螺   ±250°/s -> dps = raw * 250.0f / 32768.0f    （131 LSB/(°/s)）
  *   温度           -> ℃   = raw / 326.8f + 25.0f
  *
  * 数据取自 0x3B 起的 14 字节突发读：ax,ay,az,temp,gx,gy,gz，各 2 字节大端。
  *
  * 注意：本工程链接 nano 库，不带浮点格式化，本模块打印浮点一律走内部
  *       定点格式化，源码里禁止 printf("%f")。
  */
#ifndef __ICM20608_H
#define __ICM20608_H

#include <stdint.h>
#include <stdbool.h>

/* ==================== 返回值 ==================== */

#define ICM_OK              0       /* 成功 */
#define ICM_ERR_NOCHIP      (-1)    /* 0x68/0x69 都没有 ACK */
#define ICM_ERR_I2C         (-2)    /* 寄存器读写失败（总线被拉低等） */
#define ICM_ERR_ID          (-3)    /* WHO_AM_I 不是放行型号 */
#define ICM_ERR_CFG         (-4)    /* 配置回读不一致 */
#define ICM_ERR_DATA        (-5)    /* 读回数据全 0，判为器件无输出 */

/* ==================== 数据结构 ==================== */

typedef struct
{
    int16_t ax, ay, az;             /* 原始 ADC 值 */
    int16_t gx, gy, gz;
    int16_t temp_raw;
    float   ax_g, ay_g, az_g;       /* 换算成 g */
    float   gx_dps, gy_dps, gz_dps; /* 换算成 °/s */
    float   temp_c;
} ICM20608_Data;

/* ==================== 接口 ==================== */

/**
  * 函    数：探测器件并完成复位与量程配置
  * 参    数：无
  * 返 回 值：0 = 成功；负 = 错误码（ICM_ERR_*）
  * 说    明：内部会先 I2C2_Init()，只在上电阶段调用一次；复位等待是本函数里
  *           唯一的一次 Delay_Ms，Icm_Task() 里没有任何等待。
  */
int Icm_Init(void);

/**
  * 函    数：非阻塞采样任务，主循环每圈调用
  * 参    数：无
  * 返 回 值：无
  * 说    明：到点才读一次 14 字节；失败先快速补采，连续失败判 i2c_err 并降频重试。
  */
void Icm_Task(void);

/**
  * 函    数：器件是否可用（已配置且最近采样正常）
  * 参    数：无
  * 返 回 值：true = ready
  */
bool Icm_Ready(void);

/**
  * 函    数：状态短字符串（CLI 显示）
  * 参    数：无
  * 返 回 值："off" / "ready" / "i2c_err" / "no_chip"
  */
const char *Icm_StateStr(void);

/**
  * 函    数：最近一次探测/错误的信息说明
  * 参    数：无
  * 返 回 值：静态字符串，如 "icm20608 addr=0x68 id=0xAF"
  */
const char *Icm_Info(void);

/**
  * 函    数：WHO_AM_I(0x75) 读到的原始值
  * 参    数：无
  * 返 回 值：0xAF / 0x12 / 0x70；0 = 还没读到
  */
uint8_t Icm_WhoAmI(void);

/**
  * 函    数：取最近一次采样结果（不触发 I2C 读）
  * 参    数：out 输出结构
  * 返 回 值：true = 有过一次成功采样
  */
bool Icm_Read(ICM20608_Data *out);

/**
  * 函    数：立刻采一次（自检 / CLI 用，会占用约 2ms 总线）
  * 参    数：无
  * 返 回 值：true = 读到并已换算
  */
bool Icm_SampleNow(void);

/**
  * 函    数：自检：器件在线则打印 WHO_AM_I 与换算结果
  * 参    数：无
  * 返 回 值：0 = 通过；负 = 错误码（见 ICM_ERR_*）
  */
int Icm_SelfTest(void);

/**
  * 函    数：设置采样周期
  * 参    数：ms 周期，毫秒（超出 2~1000 会被夹到边界）
  * 返 回 值：无
  */
void Icm_SetSampleMs(uint16_t ms);

#endif /* __ICM20608_H */
