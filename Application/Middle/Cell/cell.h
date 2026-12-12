/**
  * 蜂窝（4G）后端统一接口：EC600M（官方）/ ML307C（借测）二选一
  *
  * 为什么要有这层：
  *   官方实验 13 网关用 EC600M + QMT 系列 AT；手上只有 ML307C + MIPCALL/MQTT 系列。
  *   两者不能混用指令，但上层（角色任务、MQTT 业务）应当完全一样，
  *   所以这里把「连接 → 订阅 → 发布 → 下行回调」收成一套接口，
  *   后端用编译期宏切换，换模块不动业务代码。
  *
  * 官方 MQTT 参数（实验 13 网关 EC600M.h，落地比赛时要换成实际平台参数）：
  *   服务器 113.249.110.7:1883
  *   ClientID "S&ZNWLSXYJPT01&152&12"  用户 admin / 密码 admin123
  *   上行 /152/ZNWLSXYJPT01/property/post
  *   下行 /152/ZNWLSXYJPT01/function/get
  *
  * EC600M 发布必须是两步：先 AT+QMTPUB 等 '>'，再发 JSON 原始字节 + 0x1A。
  * 全程非阻塞状态机，断网重连不卡主循环。
  */
#ifndef __CELL_H
#define __CELL_H

#include <stdint.h>
#include <stdbool.h>

/* ==================== 后端选择（二选一）==================== */
#define CELL_BACKEND_EC600M     1
#define CELL_BACKEND_ML307      0

/* 1 = 启用蜂窝模块；0 = 编成空函数 */
#define CELL_ENABLE             1

/* 4G 挂哪个串口：UART_4G = UART4(PC10/PC11) 115200 */
#define CELL_UART_CH            UART_4G

/* MQTT 参数（官方默认值，比赛前必须换成实际账号） */
#define CELL_MQTT_HOST          "113.249.110.7"
#define CELL_MQTT_PORT          "1883"
#define CELL_MQTT_CLIENT_ID     "S&ZNWLSXYJPT01&152&12"
#define CELL_MQTT_USER          "admin"
#define CELL_MQTT_PASS          "admin123"
#define CELL_MQTT_PUB_TOPIC     "/152/ZNWLSXYJPT01/property/post"
#define CELL_MQTT_SUB_TOPIC     "/152/ZNWLSXYJPT01/function/get"

/* 下行 JSON 最大长度 */
#define CELL_RX_JSON_MAX        256U

/* 重连间隔 */
#define CELL_RECONNECT_MS       5000U

typedef enum
{
    CELL_ST_IDLE = 0,
    CELL_ST_AT,
    CELL_ST_NET,
    CELL_ST_OPEN,
    CELL_ST_CONN,
    CELL_ST_SUB,
    CELL_ST_READY,
    CELL_ST_ERROR
} cell_state_t;

/* 下行回调：收到平台 JSON 时调用（在 Cell_Task 上下文） */
typedef void (*cell_downlink_cb_t)(const char *json);

/**
  * 函    数：初始化（清状态；串口由 Uart_Init 配置）
  */
void Cell_Init(void);

/**
  * 函    数：周期任务：推进 AT 状态机、收下行、超时重连
  */
void Cell_Task(void);

/**
  * 函    数：是否已连上 MQTT（可发布）
  */
bool Cell_Ready(void);

/**
  * 函    数：发布一条 JSON 到 property/post（非阻塞入队）
  * 返 回 值：true = 已入队；false = 未就绪/缓冲满
  */
bool Cell_Publish(const char *json);

/**
  * 函    数：设置下行处理回调
  */
void Cell_SetDownlink(cell_downlink_cb_t cb);

/**
  * 函    数：当前状态短字符串（CLI 显示）
  */
const char *Cell_StateStr(void);

/**
  * 函    数：状态机统计
  */
void Cell_Stats(uint32_t *ok, uint32_t *err);

/**
  * 函    数：自检：AT 指令组包/下发/0x1A 结尾、下行 JSON 提取（不碰串口）
  * 返 回 值：0 = 全过；非 0 = 第几项失败
  */
int Cell_SelfTest(void);

#endif /* __CELL_H */