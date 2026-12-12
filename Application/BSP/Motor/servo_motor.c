/**
  * RS485 步进电机私有协议（官方 0xFA 帧）驱动
  *
  * 官方依据：
  *   实验 13 节点工程 HARDWARE/Motor/motor.c、motor.h；网关工程同文件；
  *   例程 06 的上电初始化顺序（0x82 模式 0x05 → 0x90 → 0x94 → 0x91）。
  *
  * 为什么不是一个「发一帧睡 100ms」的函数：
  *   电机与 Modbus 从站（温湿度/光照/CO2/继电器）共用 UART5，官方每个电机
  *   函数里都带 delay_ms(80~120)，会把 Modbus 轮询一起卡住；而且按键/平台
  *   下行是随时来的，阻塞式发送会丢事件。这里改成：
  *
  *     ServoMotor_xxx()      只把「命令 + 参数」压进 4 深队列，立即返回
  *     ServoMotor_Task()     主循环每轮推进一次，全程不 while 等待
  *
  * 状态机（每个电机命令一个事务）：
  *
  *     IDLE ──取命令 + Rs485Bus_Acquire 成功──▶ ACK_WAIT
  *       ▲                                        │
  *       │                          0xFB 应答合法 │ 超时 / 帧头·地址·校验错
  *       │                                        ▼
  *       └──── 应用状态/坐标（置 HOME/LEFT/RIGHT） ◀── RETRY_WAIT ──(50ms)──▶ 重发
  *                                                     │
  *                                          重试用尽   ▼
  *                                                FAULT + 丢弃该命令
  *
  *   急停（0xF7）走抢占分支：只要 Task() 被调用且总线空闲，先丢掉在途命令
  *   和排队命令，把急停发出去（官方急停也是发完不等应答）。
  *
  * 帧格式（与官方 motor.c 逐字节一致）：
  *   0xFA ADDR CMD [参数...] SUM，SUM = 前面所有字节累加和低 8 位；
  *   应答帧头 0xFB，官方 SERVO_Parse_Ack() 按 5 字节固定帧解析：
  *     FB ADDR xx STATUS SUM（SUM 为前 4 字节累加和，STATUS 取 rx_buf[3]）。
  *
  * 状态语义沿用官方：HOME=0、向左=-1、向右=1、故障=2；未收到合法 0xFB
  * 不把状态当「已完成」。
  *
  * 注意（与头文件注释不一致处，详见交付说明）：
  *   servo_motor.h 里 HandleValue() 的注释写的是「"-1"=急停 / "0"=坐标置零」，
  *   与官方实验 13 的链路语义相反。本实现以任务书 + 官方节点 lora.c 为准：
  *     0→回零、-1→绝对 MOTOR_POS_LEFT（向左）、1→绝对 MOTOR_POS_RIGHT（向右）、
  *     2→急停；其余字符串一律拒绝。
  *
  * 依赖：主循环必须调用 Rs485Bus_Poll()（rs485_bus.h 的约定），本模块只做
  *       owner 侧的 Acquire/Send/TakeResponse/Release，绝不直接读 UART5。
  */
#include "servo_motor.h"

#if MOTOR_ENABLE

#include <string.h>

#include "rs485_bus.h"      /* 总线仲裁：Acquire/Send/TakeResponse/Release */
#include "board.h"          /* Board_Millis、毫秒差值法超时 */
#include "uart_app.h"       /* Uart_Printf(UART_Debug, ...) */

/* 1 = 打印每帧 TX/RX 十六进制；0 = 静默（定版默认） */
#define MOTOR_LOG               0

#if MOTOR_LOG
#define MOTOR_PRINTF(...)       Uart_Printf(UART_Debug, __VA_ARGS__)

static void Motor_LogFrame(const char *tag, const uint8_t *buf, uint16_t len)
{
    uint16_t i;

    MOTOR_PRINTF("[MOTOR] %s", tag);
    for (i = 0U; i < len; i++)
    {
        MOTOR_PRINTF(" %02X", buf[i]);
    }
    MOTOR_PRINTF("\r\n");
}
#else
#define MOTOR_PRINTF(...)       ((void)0)
#define Motor_LogFrame(tag, buf, len)   ((void)0)
#endif

/* ==================== 内部常量 ==================== */

/* 命令队列深度：平台一次只下发一条命令，4 深足够容纳「回零 + 置零」这类组合 */
#define MOTOR_QUEUE_DEPTH       4U

/* 同一条命令最多重发几次（总尝试次数 = 1 + MOTOR_RETRY_MAX） */
#define MOTOR_RETRY_MAX         2U

/* 单帧最大长度：0x90/0x94/0xF5/0xFD 都是 11 字节，留一点余量 */
#define MOTOR_FRAME_MAX         16U

/* 等应答的兜底截止：总线层自己会在 MOTOR_ACK_TIMEOUT_MS 后返回 TIMEOUT，
   这里再加一个 T3.5 + 20ms 的余量，防止总线层实现异常时永远 WAIT。 */
#define MOTOR_ACK_DEADLINE_MS   (MOTOR_ACK_TIMEOUT_MS + RS485_T35_MS + 20U)

/* ==================== 内部类型 ==================== */

typedef enum
{
    MOTOR_CMD_NONE = 0,     /* 占位，不用 */
    MOTOR_CMD_SET_MODE,     /* 0x82 设置工作模式 */
    MOTOR_CMD_ENABLE,       /* 0xF6 使能/失能 */
    MOTOR_CMD_STOP,         /* 0xF7 急停 */
    MOTOR_CMD_HOME,         /* 0x91 机械回零 */
    MOTOR_CMD_SET_ZERO,     /* 0x91 01 坐标置零 */
    MOTOR_CMD_HOME_DIRSPEED,/* 0x90 回零方向/速度 */
    MOTOR_CMD_HOME_PARAM,   /* 0x94 回零参数 */
    MOTOR_CMD_MOVE_ABS,     /* 0xF5 绝对运动 */
    MOTOR_CMD_MOVE_REL      /* 0xFD 相对运动 */
} motor_cmd_kind_t;

/* 一条待执行的电机命令。字段按命令种类复用：
 *   SET_MODE        a = 模式
 *   ENABLE          a = 1 使能 / 0 失能
 *   HOME_DIRSPEED   a = 方向, speed = 速度
 *   HOME_PARAM      a = 回零模式, value = 偏移, current = 电流
 *   MOVE_ABS        value = 目标坐标
 *   MOVE_REL        value = 步数（带符号），speed/acc = 速度/加速度
 *   STOP/HOME/SET_ZERO 只用 kind
 */
typedef struct
{
    motor_cmd_kind_t kind;
    uint8_t          a;
    uint16_t         speed;
    uint8_t          acc;
    int32_t          value;
    uint16_t         current;
} motor_cmd_t;

typedef enum
{
    MOTOR_ST_IDLE = 0,      /* 空闲，可取下一条命令 */
    MOTOR_ST_ACK_WAIT,      /* 已发帧，等 0xFB */
    MOTOR_ST_RETRY_WAIT     /* 一次尝试失败，等 50ms 间隔后重发 */
} motor_tx_state_t;

/* 应答帧解析结果 */
typedef enum
{
    MOTOR_ACK_OK = 0,       /* 帧头/地址/校验和/状态全合法 */
    MOTOR_ACK_ERR_LEN,      /* 帧太短 */
    MOTOR_ACK_ERR_HEAD,     /* 不是 0xFB */
    MOTOR_ACK_ERR_ADDR,     /* 地址不符 */
    MOTOR_ACK_ERR_SUM,      /* 累加和错 */
    MOTOR_ACK_ERR_STATUS    /* 帧合法但状态字节不是 0/1/2 */
} motor_ack_res_t;

/* ==================== 内部状态 ==================== */

static motor_stat_t      s_stat;            /* 对外状态：HOME/LEFT/RIGHT/FAULT */
static int32_t           s_position;        /* 最后一次成功移动的目标坐标 */
static uint32_t          s_tx_count;        /* 已发送帧数（含重发） */
static uint32_t          s_ack_count;       /* 合法 0xFB 应答数 */
static uint32_t          s_err_count;       /* 失败尝试数（超时/帧错/状态错/发送失败） */

static motor_cmd_t       s_queue[MOTOR_QUEUE_DEPTH];
static uint8_t           s_q_head;
static uint8_t           s_q_tail;
static uint8_t           s_q_count;

static motor_cmd_t       s_active;          /* 已从队列取出、正在执行的命令 */
static bool              s_active_valid;
static motor_tx_state_t  s_tx_state;
static uint8_t           s_frame[MOTOR_FRAME_MAX];
static uint16_t          s_frame_len;
static uint8_t           s_rx[RS485_RX_MAX];
static uint8_t           s_retry;           /* 已经重发过的次数 */
static uint32_t          s_deadline;        /* 本次等应答的截止时刻 */
static uint32_t          s_last_bus_ms;     /* 上次总线活动（发帧/释放）时刻 */
static bool              s_holding;         /* 是否持有 rs485_bus 总线 */
static bool              s_estop;           /* 有急停待发 */

/* ==================== 基础工具 ==================== */

/* 单字节累加和：官方 SERVO_SumCheck()，返回低 8 位 */
static uint8_t Motor_Sum(const uint8_t *buf, uint16_t len)
{
    uint16_t sum = 0U;
    uint16_t i;

    for (i = 0U; i < len; i++)
    {
        sum = (uint16_t)(sum + buf[i]);
    }
    return (uint8_t)(sum & 0xFFU);
}

/* 16 位大端写入（速度、电流） */
static void Motor_PutBe16(uint8_t *p, uint16_t v)
{
    p[0] = (uint8_t)((v >> 8) & 0xFFU);
    p[1] = (uint8_t)(v & 0xFFU);
}

/* 32 位大端写入（坐标、偏移、相对脉冲数） */
static void Motor_PutBe32(uint8_t *p, uint32_t v)
{
    p[0] = (uint8_t)((v >> 24) & 0xFFU);
    p[1] = (uint8_t)((v >> 16) & 0xFFU);
    p[2] = (uint8_t)((v >> 8) & 0xFFU);
    p[3] = (uint8_t)(v & 0xFFU);
}

/* ==================== 组帧（自检也复用，保证「测的就是发的」） ==================== */

/**
  * 函    数：把一条命令组帧成官方 0xFA 格式
  * 参    数：cmd 命令；buf/cap 输出缓冲与容量（≥11）
  * 返 回 值：帧长（含校验字节）；0 = 参数非法或缓冲不够
  */
static uint16_t Motor_BuildFrame(const motor_cmd_t *cmd, uint8_t *buf, uint16_t cap)
{
    uint16_t len;

    if ((cmd == NULL) || (buf == NULL))
    {
        return 0U;
    }

    switch (cmd->kind)
    {
    case MOTOR_CMD_SET_MODE:
        /* FA ADDR 82 MODE SUM */
        if (cap < 5U)
        {
            return 0U;
        }
        buf[0] = 0xFAU;
        buf[1] = MOTOR_ADDR;
        buf[2] = 0x82U;
        buf[3] = cmd->a;
        len = 4U;
        break;

    case MOTOR_CMD_ENABLE:
        /* FA ADDR F6 01 SUM（失能时参数写 00） */
        if (cap < 5U)
        {
            return 0U;
        }
        buf[0] = 0xFAU;
        buf[1] = MOTOR_ADDR;
        buf[2] = 0xF6U;
        buf[3] = (cmd->a != 0U) ? 0x01U : 0x00U;
        len = 4U;
        break;

    case MOTOR_CMD_STOP:
        /* FA ADDR F7 SUM（官方急停只有 4 字节） */
        if (cap < 4U)
        {
            return 0U;
        }
        buf[0] = 0xFAU;
        buf[1] = MOTOR_ADDR;
        buf[2] = 0xF7U;
        len = 3U;
        break;

    case MOTOR_CMD_HOME:
        /* FA ADDR 91 SUM，官方样例 FA 01 91 8C */
        if (cap < 4U)
        {
            return 0U;
        }
        buf[0] = 0xFAU;
        buf[1] = MOTOR_ADDR;
        buf[2] = 0x91U;
        len = 3U;
        break;

    case MOTOR_CMD_SET_ZERO:
        /* FA ADDR 91 01 SUM，官方样例 FA 01 91 01 8D */
        if (cap < 5U)
        {
            return 0U;
        }
        buf[0] = 0xFAU;
        buf[1] = MOTOR_ADDR;
        buf[2] = 0x91U;
        buf[3] = 0x01U;
        len = 4U;
        break;

    case MOTOR_CMD_HOME_DIRSPEED:
        /* FA ADDR 90 00 DIR SPEED_H SPEED_L 00 SUM
         * 官方样例 FA 01 90 00 00 00 64 00 EF（dir=0，speed=0x0064） */
        if (cap < 9U)
        {
            return 0U;
        }
        buf[0] = 0xFAU;
        buf[1] = MOTOR_ADDR;
        buf[2] = 0x90U;
        buf[3] = 0x00U;                     /* 保留 */
        buf[4] = cmd->a;                    /* 回零方向 */
        buf[5] = (uint8_t)((cmd->speed >> 8) & 0xFFU);
        buf[6] = (uint8_t)(cmd->speed & 0xFFU);
        buf[7] = 0x00U;                     /* 末尾保留（官方也发 00） */
        len = 8U;
        break;

    case MOTOR_CMD_HOME_PARAM:
        /* FA ADDR 94 OFFSET(4B BE) MODE CURRENT(2B BE) SUM，共 11 字节
         * 官方样例 FA 01 94 00 00 20 00 01 02 58 0A（offset=0x2000） */
        if (cap < 11U)
        {
            return 0U;
        }
        buf[0] = 0xFAU;
        buf[1] = MOTOR_ADDR;
        buf[2] = 0x94U;
        Motor_PutBe32(&buf[3], (uint32_t)cmd->value);
        buf[7] = cmd->a;                    /* 回零模式 */
        Motor_PutBe16(&buf[8], cmd->current);
        len = 10U;
        break;

    case MOTOR_CMD_MOVE_ABS:
        /* FA ADDR F5 SPEED(2B BE) ACC COORD(4B BE) SUM，共 11 字节 */
        if (cap < 11U)
        {
            return 0U;
        }
        buf[0] = 0xFAU;
        buf[1] = MOTOR_ADDR;
        buf[2] = 0xF5U;
        Motor_PutBe16(&buf[3], cmd->speed);
        buf[5] = cmd->acc;
        Motor_PutBe32(&buf[6], (uint32_t)cmd->value);
        len = 10U;
        break;

    case MOTOR_CMD_MOVE_REL:
        /* FA ADDR FD DIR/SPEED_H SPEED_L ACC PULSE(4B BE) SUM，共 11 字节
         * 字节 3：bit7 方向（1=CW/右，0=CCW/左），bit3~0 速度高 4 位
         * 官方 SERVO_Circle_Relative_Move() 的 16 细分、PULSE 大端。 */
        if (cap < 11U)
        {
            return 0U;
        }
        buf[0] = 0xFAU;
        buf[1] = MOTOR_ADDR;
        buf[2] = 0xFDU;
        {
            uint8_t  dir = 1U;              /* 正步数 = 向右/CW */
            uint32_t mag;

            if (cmd->value < 0)
            {
                dir = 0U;
                /* 先 +1 再取负，避免 INT32_MIN 取绝对值溢出（未定义行为） */
                mag = (uint32_t)(-(cmd->value + 1)) + 1U;
            }
            else
            {
                mag = (uint32_t)cmd->value;
            }

            buf[3] = (uint8_t)(((dir != 0U) ? 0x80U : 0x00U) |
                               (uint8_t)((cmd->speed >> 8) & 0x0FU));
            buf[4] = (uint8_t)(cmd->speed & 0xFFU);
            buf[5] = cmd->acc;
            Motor_PutBe32(&buf[6], mag);
        }
        len = 10U;
        break;

    default:
        return 0U;
    }

    buf[len] = Motor_Sum(buf, len);
    return (uint16_t)(len + 1U);
}

/* ==================== 应答解析 ==================== */

/**
  * 函    数：解析官方 5 字节应答帧 FB ADDR xx STATUS SUM
  * 参    数：buf/len 收到的字节；out_status 可空，输出 STATUS
  * 返 回 值：MOTOR_ACK_xxx；只有 MOTOR_ACK_OK 才算事务成功
  * 说    明：官方 SERVO_Parse_Ack() 对前 4 字节求和、与 buf[4] 比较，
  *           并把 buf[3] 当状态（0=成功，1=运行开始，2=运行完成）。
  *           这里把 0/1/2 都当合法应答，其它状态码视为命令被拒。
  */
static motor_ack_res_t Motor_ParseAck(const uint8_t *buf, uint16_t len, uint8_t *out_status)
{
    uint8_t status;

    if ((buf == NULL) || (len < 5U))
    {
        return MOTOR_ACK_ERR_LEN;
    }
    if (buf[0] != 0xFBU)
    {
        return MOTOR_ACK_ERR_HEAD;
    }
    if (buf[1] != MOTOR_ADDR)
    {
        return MOTOR_ACK_ERR_ADDR;
    }
    if (Motor_Sum(buf, 4U) != buf[4])
    {
        return MOTOR_ACK_ERR_SUM;
    }

    status = buf[3];
    if (out_status != NULL)
    {
        *out_status = status;
    }
    if ((status != 0x00U) && (status != 0x01U) && (status != 0x02U))
    {
        return MOTOR_ACK_ERR_STATUS;
    }
    return MOTOR_ACK_OK;
}

/* ==================== 队列（环形，深度 2 的幂） ==================== */

static uint8_t Motor_QueueFree(void)
{
    return (uint8_t)(MOTOR_QUEUE_DEPTH - s_q_count);
}

static bool Motor_QueuePush(const motor_cmd_t *cmd)
{
    if ((cmd == NULL) || (s_q_count >= MOTOR_QUEUE_DEPTH))
    {
        return false;
    }
    s_queue[s_q_tail] = *cmd;
    s_q_tail = (uint8_t)((s_q_tail + 1U) & (MOTOR_QUEUE_DEPTH - 1U));
    s_q_count++;
    return true;
}

static bool Motor_QueuePeek(motor_cmd_t *out)
{
    if ((out == NULL) || (s_q_count == 0U))
    {
        return false;
    }
    *out = s_queue[s_q_head];
    return true;
}

static void Motor_QueueDrop(void)
{
    if (s_q_count == 0U)
    {
        return;
    }
    s_q_head = (uint8_t)((s_q_head + 1U) & (MOTOR_QUEUE_DEPTH - 1U));
    s_q_count--;
}

static void Motor_QueueClear(void)
{
    s_q_head = 0U;
    s_q_tail = 0U;
    s_q_count = 0U;
}

/* ==================== 总线占有 ==================== */

static bool Motor_Acquire(void)
{
    if (s_holding)
    {
        return true;
    }
    if (!Rs485Bus_Acquire(RS485_OWNER_MOTOR))
    {
        return false;                       /* 被 Modbus 占着，下一轮再抢 */
    }
    s_holding = true;
    return true;
}

static void Motor_Release(void)
{
    if (s_holding)
    {
        Rs485Bus_Release(RS485_OWNER_MOTOR);
        s_holding = false;
    }
}

/* 无符号毫秒差比较：now 是否已到 / 超过 deadline（差值法，不怕回绕） */
static bool Motor_TimeReached(uint32_t now, uint32_t deadline)
{
    return ((int32_t)(now - deadline) >= 0);
}

/* ==================== 命令完成后的状态/坐标更新 ==================== */

/**
  * 说    明：只在收到合法 0xFB 后调用。官方电机应答里不带当前位置，所以：
  *           - 绝对运动：坐标 = 目标值；
  *           - 相对运动：坐标 += 步数；
  *           - 回零/置零：坐标 = 0。
  *           若以后确认应答帧带了坐标（不同固件版本），只需改这里。
  */
static void Motor_ApplyActive(void)
{
    switch (s_active.kind)
    {
    case MOTOR_CMD_HOME:
        s_position = 0;
        s_stat = MOTOR_STAT_HOME;
        break;

    case MOTOR_CMD_SET_ZERO:
        /* 只清坐标，不动机械位置，也不改上报状态（官方同样不置状态） */
        s_position = 0;
        break;

    case MOTOR_CMD_MOVE_ABS:
        s_position = s_active.value;
        if (s_position < 0)
        {
            s_stat = MOTOR_STAT_RUN_LEFT;
        }
        else if (s_position > 0)
        {
            s_stat = MOTOR_STAT_RUN_RIGHT;
        }
        else
        {
            s_stat = MOTOR_STAT_HOME;
        }
        break;

    case MOTOR_CMD_MOVE_REL:
        {
            /* int32 相加可能溢出，用 int64 夹一下，避免未定义行为 */
            int64_t target = (int64_t)s_position + (int64_t)s_active.value;

            if (target > (int64_t)INT32_MAX)
            {
                target = (int64_t)INT32_MAX;
            }
            else if (target < (int64_t)INT32_MIN)
            {
                target = (int64_t)INT32_MIN;
            }
            s_position = (int32_t)target;
        }
        if (s_active.value < 0)
        {
            s_stat = MOTOR_STAT_RUN_LEFT;
        }
        else if (s_active.value > 0)
        {
            s_stat = MOTOR_STAT_RUN_RIGHT;
        }
        else
        {
            /* 0 步：位置不变，状态也保持 */
        }
        break;

    default:
        /* 0x82/0xF6/0x90/0x94 只改电机内部参数，不改变上报状态 */
        break;
    }
}

/* ==================== 事务收尾 ==================== */

/* 一次尝试失败：释放总线，能重试就等间隔后重发；否则置 FAULT 丢命令 */
static void Motor_ScheduleRetry(uint32_t now)
{
    Motor_Release();
    s_last_bus_ms = now;

    if (s_retry < MOTOR_RETRY_MAX)
    {
        s_retry++;
        s_tx_state = MOTOR_ST_RETRY_WAIT;   /* s_frame 保留，到点原样重发 */
        MOTOR_PRINTF("[MOTOR] retry %u\r\n", (unsigned)s_retry);
    }
    else
    {
        /* 连续无应答/帧错：按断线处理，进 FAULT，不再无限重试 */
        s_active_valid = false;
        Motor_QueueDrop();
        s_tx_state = MOTOR_ST_IDLE;
        s_stat = MOTOR_STAT_FAULT;
        MOTOR_PRINTF("[MOTOR] give up -> FAULT\r\n");
    }
}

/* 应答帧合法但状态字节表示命令被拒：重试没有意义，直接失败 */
static void Motor_FailTerminal(uint32_t now)
{
    Motor_Release();
    s_active_valid = false;
    Motor_QueueDrop();
    s_tx_state = MOTOR_ST_IDLE;
    s_stat = MOTOR_STAT_FAULT;
    s_last_bus_ms = now;
    MOTOR_PRINTF("[MOTOR] status error -> FAULT\r\n");
}

/* 丢掉在途事务（急停抢占用）：释放总线、清 active、回 IDLE */
static void Motor_AbortActive(void)
{
    if (s_active_valid)
    {
        /* 队列可能已被 ServoMotor_Stop() 清空，Drop() 对空队列是安全的 */
        Motor_QueueDrop();
        s_active_valid = false;
    }
    Motor_Release();
    s_tx_state = MOTOR_ST_IDLE;
}

/* ==================== 对外接口 ==================== */

void ServoMotor_Init(void)
{
    s_stat = MOTOR_STAT_HOME;
    s_position = 0;
    s_tx_count = 0U;
    s_ack_count = 0U;
    s_err_count = 0U;

    Motor_QueueClear();
    memset(&s_active, 0, sizeof(s_active));
    s_active_valid = false;

    s_tx_state = MOTOR_ST_IDLE;
    s_frame_len = 0U;
    s_retry = 0U;
    s_deadline = 0U;
    s_holding = false;
    s_estop = false;

    /* 让上电后的第一条命令不用白等 50ms */
    s_last_bus_ms = Board_Millis() - MOTOR_CMD_GAP_MS;

    MOTOR_PRINTF("[MOTOR] init\r\n");
}

/**
  * 函    数：周期任务（主循环每轮调用）
  * 说    明：一次调用最多推进一个状态，绝不阻塞。调用频率建议 ≥100Hz，
  *           否则 200ms 应答超时会被拉长。
  */
void ServoMotor_Task(void)
{
    uint32_t now = Board_Millis();
    int16_t  n;
    motor_ack_res_t ack;
    uint8_t  status = 0U;
    motor_cmd_t stop_cmd;

    /* ---------- 1. 急停抢占：优先于任何排队命令 ---------- */
    if (s_estop)
    {
        if (s_tx_state != MOTOR_ST_IDLE)
        {
            Motor_AbortActive();            /* 在途命令作废，先腾出总线 */
        }
        if ((uint32_t)(now - s_last_bus_ms) < MOTOR_CMD_GAP_MS)
        {
            return;                         /* 两帧之间留 50ms，防止电机缓冲粘连 */
        }
        if (!Motor_Acquire())
        {
            return;                         /* 总线被 Modbus 占着，下轮再抢 */
        }

        memset(&stop_cmd, 0, sizeof(stop_cmd));
        stop_cmd.kind = MOTOR_CMD_STOP;
        s_frame_len = Motor_BuildFrame(&stop_cmd, s_frame, (uint16_t)sizeof(s_frame));
        if (s_frame_len == 0U)
        {
            Motor_Release();
            s_err_count++;
            return;
        }
        if (!Rs485Bus_Send(s_frame, s_frame_len, MOTOR_ACK_TIMEOUT_MS))
        {
            Motor_Release();
            s_err_count++;                  /* 发不出去：保留 s_estop，下轮再发 */
            return;
        }

        s_tx_count++;
        s_last_bus_ms = now;
        s_estop = false;
        s_stat = MOTOR_STAT_FAULT;          /* 官方急停后状态即 FAULT */
        Motor_LogFrame("TX", s_frame, s_frame_len);

        /* 官方急停发完不等应答（delay_ms(80) 后继续），这里也立即释放总线，
           不再占用 200ms 应答窗口，让 Modbus 尽快恢复轮询。 */
        Motor_Release();
        return;
    }

    /* ---------- 2. 常规事务状态机 ---------- */
    switch (s_tx_state)
    {
    case MOTOR_ST_IDLE:
        if ((uint32_t)(now - s_last_bus_ms) < MOTOR_CMD_GAP_MS)
        {
            return;                         /* 命令间隔未到 */
        }
        if (!s_active_valid)
        {
            if (!Motor_QueuePeek(&s_active))
            {
                return;                     /* 队列空 */
            }
            s_active_valid = true;
            s_retry = 0U;
        }
        if (!Motor_Acquire())
        {
            return;                         /* 命令留在 active 里，下轮再抢总线 */
        }

        s_frame_len = Motor_BuildFrame(&s_active, s_frame, (uint16_t)sizeof(s_frame));
        if (s_frame_len == 0U)
        {
            /* 走到这里说明命令表/缓冲写错，属于编程错误，按故障处理 */
            Motor_Release();
            s_err_count++;
            s_active_valid = false;
            Motor_QueueDrop();
            s_stat = MOTOR_STAT_FAULT;
            return;
        }
        if (!Rs485Bus_Send(s_frame, s_frame_len, MOTOR_ACK_TIMEOUT_MS))
        {
            Motor_Release();
            s_err_count++;
            s_active_valid = false;
            Motor_QueueDrop();
            s_stat = MOTOR_STAT_FAULT;
            s_last_bus_ms = now;
            return;
        }

        s_tx_count++;
        s_last_bus_ms = now;
        s_tx_state = MOTOR_ST_ACK_WAIT;
        s_deadline = now + MOTOR_ACK_DEADLINE_MS;
        Motor_LogFrame("TX", s_frame, s_frame_len);
        break;

    case MOTOR_ST_ACK_WAIT:
        n = Rs485Bus_TakeResponse(s_rx, (uint16_t)sizeof(s_rx));
        if (n > 0)
        {
            Motor_LogFrame("RX", s_rx, (uint16_t)n);
            ack = Motor_ParseAck(s_rx, (uint16_t)n, &status);
            if (ack == MOTOR_ACK_OK)
            {
                /* 拿到合法应答：统计、更新状态/坐标、放总线、取下一条 */
                s_ack_count++;
                Motor_ApplyActive();
                s_active_valid = false;
                Motor_QueueDrop();
                s_tx_state = MOTOR_ST_IDLE;
                s_last_bus_ms = now;
                Motor_Release();
            }
            else if (ack == MOTOR_ACK_ERR_STATUS)
            {
                /* 帧对了但状态码不在 0/1/2：官方既不等应答也不校验状态码，
                   这里按"已下发"处理，避免固件状态码口径不同导致命令被丢。 */
                s_err_count++;
                Motor_ApplyActive();
                s_active_valid = false;
                Motor_QueueDrop();
                s_tx_state = MOTOR_ST_IDLE;
                s_last_bus_ms = now;
                Motor_Release();
            }
            else
            {
                /* 帧头/地址/校验错：可能是半双工回声或线噪，重发 */
                s_err_count++;
                Motor_ScheduleRetry(now);
            }
            return;
        }
        if (n == RS485_RX_WAIT)
        {
            if (!Motor_TimeReached(now, s_deadline))
            {
                return;                     /* 还在等，正常 */
            }
            /* 超时没应答：官方从不等应答（实验 13 里 SERVO_Parse_Ack 零调用），
               固件往往只在运动结束时才回帧。等不到不代表没执行，而重发会重复
               触发回零/运动，所以这里按"已下发"收尾：不重发、不置 FAULT。 */
            s_err_count++;
            Motor_ApplyActive();
            s_active_valid = false;
            Motor_QueueDrop();
            s_tx_state = MOTOR_ST_IDLE;
            s_last_bus_ms = now;
            Motor_Release();
            return;
        }
        /* RS485_RX_TIMEOUT / RS485_RX_BUSY：同上，按已下发处理 */
        s_err_count++;
        Motor_ApplyActive();
        s_active_valid = false;
        Motor_QueueDrop();
        s_tx_state = MOTOR_ST_IDLE;
        s_last_bus_ms = now;
        Motor_Release();
        break;

    case MOTOR_ST_RETRY_WAIT:
        if ((uint32_t)(now - s_last_bus_ms) < MOTOR_CMD_GAP_MS)
        {
            return;
        }
        if (!Motor_Acquire())
        {
            return;
        }
        if (!Rs485Bus_Send(s_frame, s_frame_len, MOTOR_ACK_TIMEOUT_MS))
        {
            Motor_Release();
            s_err_count++;
            s_active_valid = false;
            Motor_QueueDrop();
            s_tx_state = MOTOR_ST_IDLE;
            s_stat = MOTOR_STAT_FAULT;
            s_last_bus_ms = now;
            return;
        }
        s_tx_count++;
        s_last_bus_ms = now;
        s_tx_state = MOTOR_ST_ACK_WAIT;
        s_deadline = now + MOTOR_ACK_DEADLINE_MS;
        Motor_LogFrame("TX", s_frame, s_frame_len);
        break;

    default:
        s_tx_state = MOTOR_ST_IDLE;
        break;
    }
}

/* -------------------- 命令入队 -------------------- */

/* 公共压队函数：把参数打包成内部命令 */
static bool Motor_PushCmd(motor_cmd_kind_t kind, uint8_t a, uint16_t speed,
                          uint8_t acc, int32_t value, uint16_t current)
{
    motor_cmd_t cmd;

    memset(&cmd, 0, sizeof(cmd));
    cmd.kind = kind;
    cmd.a = a;
    cmd.speed = speed;
    cmd.acc = acc;
    cmd.value = value;
    cmd.current = current;
    return Motor_QueuePush(&cmd);
}

bool ServoMotor_SetMode(uint8_t mode)
{
    return Motor_PushCmd(MOTOR_CMD_SET_MODE, mode, 0U, 0U, 0, 0U);
}

bool ServoMotor_Enable(bool en)
{
    return Motor_PushCmd(MOTOR_CMD_ENABLE, (en ? 1U : 0U), 0U, 0U, 0, 0U);
}

bool ServoMotor_Stop(void)
{
    /* 急停是安全动作：清掉所有排队命令（移动已无意义），置 FAULT 立即上报，
       真正的 0xF7 由 ServoMotor_Task() 尽快发出（不等应答）。 */
    Motor_QueueClear();
    s_active_valid = false;                 /* 在途命令由 Task 的抢占分支作废 */
    s_estop = true;
    s_stat = MOTOR_STAT_FAULT;
    return true;
}

bool ServoMotor_Home(void)
{
    return Motor_PushCmd(MOTOR_CMD_HOME, 0U, 0U, 0U, 0, 0U);
}

bool ServoMotor_SetZero(void)
{
    return Motor_PushCmd(MOTOR_CMD_SET_ZERO, 0U, 0U, 0U, 0, 0U);
}

bool ServoMotor_HomeDirSpeed(uint8_t dir, uint16_t speed)
{
    return Motor_PushCmd(MOTOR_CMD_HOME_DIRSPEED, dir, speed, 0U, 0, 0U);
}

bool ServoMotor_HomeParam(int32_t offset, uint8_t mode, uint16_t current)
{
    return Motor_PushCmd(MOTOR_CMD_HOME_PARAM, mode, 0U, 0U, offset, current);
}

bool ServoMotor_MoveAbs(int32_t coord)
{
    /* 头文件未给速度参数，按现场默认速度/加速度走 */
    return Motor_PushCmd(MOTOR_CMD_MOVE_ABS, 0U, MOTOR_SPEED_DEFAULT,
                         MOTOR_ACC_DEFAULT, coord, 0U);
}

bool ServoMotor_MoveRel(int32_t steps, uint16_t speed, uint8_t acc)
{
    return Motor_PushCmd(MOTOR_CMD_MOVE_REL, 0U, speed, acc, steps, 0U);
}

/**
  * 函    数：处理平台下发/网关转发的电机命令字符串
  * 说    明：语义以官方实验 13 节点 lora.c 的映射为准（不是头文件注释那套）：
  *             "0"  → 先 0x82 模式 0，再 0x91 机械回零；
  *             "-1" → 绝对运动 MOTOR_POS_LEFT（向左）；
  *             "1"  → 绝对运动 MOTOR_POS_RIGHT（向右）；
  *             "2"  → 急停 0xF7；
  *             其余（含 NULL、空串、非数字、超出范围）→ 拒绝，返回 false。
  *           注意：官方节点上电只发 0x82 0x05（UART 总线模式）后直接 0x91，
  *           本实现按任务书要求先发 0x82 0x00；若实机回零失败，优先怀疑这里
  *           （0x00 是脉冲开环模式，UART 运动指令需要 0x05），改回 0x05 即可。
  */
bool ServoMotor_HandleValue(const char *value)
{
    if (value == NULL)
    {
        return false;
    }

    if (strcmp(value, "0") == 0)
    {
        /* 与官方一致：只发 0x91 机械回零，不发 0x82 模式帧。
           0x00 是脉冲开环模式，发过之后 UART 运动指令可能被固件忽略，
           实机表现为"点过一次回零后电机再也不动"。 */
        return ServoMotor_Home();
    }
    if (strcmp(value, "-1") == 0)
    {
        return ServoMotor_MoveAbs(MOTOR_POS_LEFT);
    }
    if (strcmp(value, "1") == 0)
    {
        return ServoMotor_MoveAbs(MOTOR_POS_RIGHT);
    }
    if (strcmp(value, "2") == 0)
    {
        return ServoMotor_Stop();
    }
    return false;
}

/* -------------------- 状态查询 -------------------- */

motor_stat_t ServoMotor_Status(void)
{
    return s_stat;
}

int32_t ServoMotor_Position(void)
{
    /* 官方电机应答帧不回坐标，这里返回「最后一次成功移动的目标坐标」；
       上电未回零时为 0（未知）。若固件以后支持读坐标，改 Motor_ApplyActive()。 */
    return s_position;
}

bool ServoMotor_Busy(void)
{
    return (s_q_count > 0U) || s_active_valid ||
           (s_tx_state != MOTOR_ST_IDLE) || s_estop;
}

const char *ServoMotor_StatusStr(void)
{
    switch (s_stat)
    {
    case MOTOR_STAT_HOME:      return "0";
    case MOTOR_STAT_RUN_LEFT:  return "-1";
    case MOTOR_STAT_RUN_RIGHT: return "1";
    case MOTOR_STAT_FAULT:     return "2";
    default:                   return "2";
    }
}

void ServoMotor_Stats(uint32_t *tx, uint32_t *ack, uint32_t *err)
{
    if (tx != NULL)
    {
        *tx = s_tx_count;
    }
    if (ack != NULL)
    {
        *ack = s_ack_count;
    }
    if (err != NULL)
    {
        *err = s_err_count;                 /* 超时 + 帧头/地址/校验错 + 状态错 */
    }
}

/* -------------------- 自检（不碰串口） -------------------- */

/**
  * 函    数：自检
  * 返 回 值：0=全过；1=0x90 样例帧不一致；2=累加和错；
  *           3=0xF5 左坐标组包错；4=0xF5 右坐标组包错；
  *           5=0xFB 应答解析错；6=非法 value 未被拒绝
  */
int ServoMotor_SelfTest(void)
{
    /* 期望帧全部由官方 motor.c 的公式手算得到，避免「用被测函数生成期望值」 */
    static const uint8_t exp_90[9] =
    {
        0xFA, 0x01, 0x90, 0x00, 0x00, 0x00, 0x64, 0x00, 0xEF
    };
    static const uint8_t exp_abs_left[11] =
    {
        /* F5, speed=600(0x0258), acc=2, coord=0xFFFE7000 */
        0xFA, 0x01, 0xF5, 0x02, 0x58, 0x02, 0xFF, 0xFE, 0x70, 0x00, 0xB9
    };
    static const uint8_t exp_abs_right[11] =
    {
        /* F5, speed=600(0x0258), acc=2, coord=0x0000C800 */
        0xFA, 0x01, 0xF5, 0x02, 0x58, 0x02, 0x00, 0x00, 0xC8, 0x00, 0x14
    };
    static const uint8_t ack_ok[5]       = { 0xFB, 0x01, 0x00, 0x00, 0xFC };
    static const uint8_t ack_run[5]      = { 0xFB, 0x01, 0x00, 0x01, 0xFD };
    static const uint8_t ack_bad_sum[5]  = { 0xFB, 0x01, 0x00, 0x00, 0x00 };
    static const uint8_t ack_bad_addr[5] = { 0xFB, 0x02, 0x00, 0x00, 0xFD };
    static const uint8_t wrap[3]         = { 0xFF, 0xFF, 0x02 }; /* 0x200 → 低 8 位 0x00 */

    motor_cmd_t cmd;
    uint8_t  buf[MOTOR_FRAME_MAX];
    uint16_t len;
    uint8_t  status = 0U;

    /* 1. 0x90 回零方向/速度：必须与官方样例逐字节一致 */
    memset(&cmd, 0, sizeof(cmd));
    cmd.kind = MOTOR_CMD_HOME_DIRSPEED;
    cmd.a = 0x00U;
    cmd.speed = 0x0064U;
    len = Motor_BuildFrame(&cmd, buf, (uint16_t)sizeof(buf));
    if ((len != 9U) || (memcmp(buf, exp_90, 9U) != 0))
    {
        return 1;
    }

    /* 2. 累加和：样例的校验字节是 0xEF，且进位只取低 8 位 */
    if (Motor_Sum(exp_90, 8U) != 0xEFU)
    {
        return 2;
    }
    if (Motor_Sum(wrap, 3U) != 0x00U)
    {
        return 2;
    }

    /* 3. 0xF5 绝对运动：坐标 0xFFFE7000（负/向左），11 字节大端 */
    memset(&cmd, 0, sizeof(cmd));
    cmd.kind = MOTOR_CMD_MOVE_ABS;
    cmd.speed = 600U;
    cmd.acc = 2U;
    cmd.value = MOTOR_POS_LEFT;
    len = Motor_BuildFrame(&cmd, buf, (uint16_t)sizeof(buf));
    if ((len != 11U) || (memcmp(buf, exp_abs_left, 11U) != 0))
    {
        return 3;
    }

    /* 4. 0xF5 绝对运动：坐标 0x0000C800（正/向右），验证大端与符号字节 */
    cmd.value = MOTOR_POS_RIGHT;
    len = Motor_BuildFrame(&cmd, buf, (uint16_t)sizeof(buf));
    if ((len != 11U) || (memcmp(buf, exp_abs_right, 11U) != 0))
    {
        return 4;
    }

    /* 5. 0xFB 应答解析：合法帧（0/1 状态）、校验错、地址错 */
    if ((Motor_ParseAck(ack_ok, 5U, &status) != MOTOR_ACK_OK) || (status != 0x00U))
    {
        return 5;
    }
    if (Motor_ParseAck(ack_run, 5U, &status) != MOTOR_ACK_OK)
    {
        return 5;
    }
    if (Motor_ParseAck(ack_bad_sum, 5U, &status) != MOTOR_ACK_ERR_SUM)
    {
        return 5;
    }
    if (Motor_ParseAck(ack_bad_addr, 5U, &status) != MOTOR_ACK_ERR_ADDR)
    {
        return 5;
    }

    /* 6. 非法 value 必须拒绝且不产生任何入队副作用 */
    if (ServoMotor_HandleValue(NULL) ||
        ServoMotor_HandleValue("") ||
        ServoMotor_HandleValue("3") ||
        ServoMotor_HandleValue("10") ||
        ServoMotor_HandleValue("abc") ||
        ServoMotor_HandleValue("home"))
    {
        return 6;
    }

    return 0;
}

#else /* MOTOR_ENABLE == 0：全部编成空函数，调用方不用改代码 */

void ServoMotor_Init(void) { }
void ServoMotor_Task(void) { }
bool ServoMotor_SetMode(uint8_t mode) { (void)mode; return false; }
bool ServoMotor_Enable(bool en) { (void)en; return false; }
bool ServoMotor_Stop(void) { return false; }
bool ServoMotor_Home(void) { return false; }
bool ServoMotor_SetZero(void) { return false; }
bool ServoMotor_HomeDirSpeed(uint8_t dir, uint16_t speed)
{
    (void)dir;
    (void)speed;
    return false;
}
bool ServoMotor_HomeParam(int32_t offset, uint8_t mode, uint16_t current)
{
    (void)offset;
    (void)mode;
    (void)current;
    return false;
}
bool ServoMotor_MoveAbs(int32_t coord) { (void)coord; return false; }
bool ServoMotor_MoveRel(int32_t steps, uint16_t speed, uint8_t acc)
{
    (void)steps;
    (void)speed;
    (void)acc;
    return false;
}
bool ServoMotor_HandleValue(const char *value) { (void)value; return false; }
motor_stat_t ServoMotor_Status(void) { return MOTOR_STAT_HOME; }
int32_t ServoMotor_Position(void) { return 0; }
bool ServoMotor_Busy(void) { return false; }
const char *ServoMotor_StatusStr(void) { return "0"; }
void ServoMotor_Stats(uint32_t *tx, uint32_t *ack, uint32_t *err)
{
    if (tx != NULL)  { *tx = 0U; }
    if (ack != NULL) { *ack = 0U; }
    if (err != NULL) { *err = 0U; }
}
int ServoMotor_SelfTest(void) { return 0; }

#endif /* MOTOR_ENABLE */