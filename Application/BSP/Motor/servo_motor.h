/**
  * RS485 步进电机私有协议（官方 0xFA 帧，与 Modbus 共用 UART5）
  *
  * 官方依据：网关/节点工程 HARDWARE/Motor/motor.c、motor.h
  *   帧头 0xFA，第二字节电机地址（默认 0x01），末字节为前面所有字节累加和低 8 位；
  *   应答帧头 0xFB。命令码：
  *     0x82 设置工作模式   FA ID 82 MODE SUM
  *     0xF6 使能           FA ID F6 01 SUM
  *     0xF7 急停           FA ID F7 SUM
  *     0xFD 相对运动       11 字节（方向/速度/加速度/圈数）
  *     0xF5 绝对运动       11 字节（速度 2B、加速度 1B、坐标 4B 大端）
  *     0x90 回零方向/速度  9 字节，样例 FA 01 90 00 00 00 64 00 EF
  *     0x94 回零参数       11 字节（偏移 4B、模式 1B、电流 2B）
  *     0x91 机械回零       FA ID 91 SUM
  *     0x91 01 坐标置零    只清坐标，不动机械位置
  *
  * 状态沿用官方：
  *   HOME=0、RUN_LEFT=-1、RUN_RIGHT=1、FAULT=2
  *   上行 JSON {"motor":"0"} / {"motor":"-1"} / {"motor":"1"} / {"motor":"2"}
  *
  * 安全与总线：
  *   - 急停优先级最高，总线占用中也要在 100ms 内发出；
  *   - 未收到 0xFB 应答不允许把状态当「已到位」；
  *   - 与 Modbus 共用 UART5 时由 rs485_bus.c 仲裁，本模块只在空闲时抢总线；
  *   - 任何等待都有超时，断线进 FAULT，不无限等。
  */
#ifndef __SERVO_MOTOR_H
#define __SERVO_MOTOR_H

#include <stdint.h>
#include <stdbool.h>

/* ==================== 现场配置 ==================== */

/* 1 = 启用；0 = 编成空函数 */
#define MOTOR_ENABLE            1

/* 电机地址（模块拨码/指令设置一致） */
#define MOTOR_ADDR              0x01U

/* 发完一帧后等 0xFB 应答的超时 */
#define MOTOR_ACK_TIMEOUT_MS    200U

/* 两条命令之间的最小间隔，防止电机模块缓冲堆积 */
#define MOTOR_CMD_GAP_MS        100U

/* 默认速度/加速度/回零参数（官方样例值，实机可再调） */
#define MOTOR_SPEED_DEFAULT     600U
#define MOTOR_ACC_DEFAULT       2U
#define MOTOR_HOME_DIR_DEFAULT  0x00U
#define MOTOR_HOME_SPEED        0x64U

/* 绝对运动坐标（官方实验 13 的 LEFT/RIGHT 目标位） */
#define MOTOR_POS_LEFT          ((int32_t)0xFFFE7000)
#define MOTOR_POS_RIGHT         ((int32_t)0x0000C800)

/* ==================== 状态 ==================== */
typedef enum
{
    MOTOR_STAT_HOME      = 0,
    MOTOR_STAT_RUN_LEFT  = -1,
    MOTOR_STAT_RUN_RIGHT = 1,
    MOTOR_STAT_FAULT     = 2
} motor_stat_t;

/* ==================== 接口 ==================== */

/**
  * 函    数：初始化（只清状态；总线由 rs485_bus.c 初始化）
  */
void ServoMotor_Init(void);

/**
  * 函    数：周期任务（主循环调用）：推进「取命令 → 抢总线 → 发帧 → 等应答」
  */
void ServoMotor_Task(void);

/**
  * 函    数：设置工作模式（0x82）
  */
bool ServoMotor_SetMode(uint8_t mode);

/**
  * 函    数：使能/失能（0xF6）
  */
bool ServoMotor_Enable(bool en);

/**
  * 函    数：急停（0xF7）
  */
bool ServoMotor_Stop(void);

/**
  * 函    数：机械回零（0x91）
  */
bool ServoMotor_Home(void);

/**
  * 函    数：坐标置零（0x91 01，不移动机械位置）
  */
bool ServoMotor_SetZero(void);

/**
  * 函    数：回零方向/速度（0x90）
  */
bool ServoMotor_HomeDirSpeed(uint8_t dir, uint16_t speed);

/**
  * 函    数：回零参数（0x94）
  */
bool ServoMotor_HomeParam(int32_t offset, uint8_t mode, uint16_t current);

/**
  * 函    数：绝对运动（0xF5）
  * 参    数：coord 目标坐标（可为负，按 4 字节大端发送）
  */
bool ServoMotor_MoveAbs(int32_t coord);

/**
  * 函    数：相对运动（0xFD）
  * 参    数：steps 步数（正=右，负=左），speed/acc 速度与加速度
  */
bool ServoMotor_MoveRel(int32_t steps, uint16_t speed, uint8_t acc);

/**
  * 函    数：处理平台下发/网关转发的电机命令字符串
  * 参    数：value 官方 JSON {"cmd":"motor","value":"x"} 里的 x
  *                 取值与上报状态同源（官方节点 lora.c 的 Motor_State_t）：
  *                 "0"=回零(HOME)  "-1"=左移  "1"=右移  "2"=急停(FAULT)
  *                 其余值一律拒绝
  * 返 回 值：true = 命令已识别并入队
  */
bool ServoMotor_HandleValue(const char *value);

/**
  * 函    数：当前状态 / 坐标 / 是否忙
  */
motor_stat_t ServoMotor_Status(void);
int32_t      ServoMotor_Position(void);
bool         ServoMotor_Busy(void);

/**
  * 函    数：状态转上行 JSON 用的字符串（"0"/"-1"/"1"/"2"）
  */
const char *ServoMotor_StatusStr(void);

/**
  * 函    数：统计（CLI 显示用）
  */
void ServoMotor_Stats(uint32_t *tx, uint32_t *ack, uint32_t *err);

/**
  * 函    数：自检：0xFA 样例帧、累加和、应答解析（不碰串口）
  * 返 回 值：0 = 全过；非 0 = 第几项失败
  */
int ServoMotor_SelfTest(void);

#endif /* __SERVO_MOTOR_H */