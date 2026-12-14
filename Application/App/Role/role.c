/**
  * 角色层实现：采集节点 NODE1 / 电机节点 NODE2 / 网关 GATEWAY（编译期三选一）
  *
  * 官方实验 13 是「节点工程 + 网关工程」两份，这里合成一份，靠 role.h 里的
  * APP_ROLE_* 选。main.c 只做 HAL 初始化 + 调 Role_Init()/Role_Task()，
  * 具体跑哪些模块、什么节奏、收到数据怎么处理，全在这一层。
  *
  * 三个角色的职责（与官方 main.c 一一对应）：
  *
  *   NODE1（采集节点，官方 exp13-节点 main.c）：
  *     每 5s 把温湿度(RS485 0x01) + 光照(PC0) + 烟雾(PC1) 组成
  *     {"Temp":"25.2","Hum":"54.1","ILL":"12345","SMOKE":"678"} 经 LoRa255 上报。
  *
  *   NODE2（电机节点，官方 NODE_2）：
  *     LoRa 收 {"cmd":"motor","value":"x"} → 0xFA 协议控步进；
  *     ADC 按键 UP=回零 / DOWN=急停 / LEFT=左位 / RIGHT=右位；
  *     状态变化时回报 {"motor":"0"}（0=HOME/-1=左/1=右/2=FAULT）。
  *
  *   GATEWAY（网关，官方 exp13-网关 main.c）：
  *     LoRa 收节点 JSON → 攒 5s → cJSON 数组 → 4G/MQTT property/post；
  *     平台下行 function/get → led/com0 本地执行，motor 转发给电机节点。
  */
#include "role.h"

#include <stdio.h>
#include <string.h>

#include "board.h"
#include "adc_sensor.h"
#include "adc_key.h"
#include "sensor.h"
#include "servo_motor.h"
#include "rs485_bus.h"
#include "modbus_rtu.h"
#include "lora.h"
#include "cell.h"
#include "radiolink.h"              /* 槽位 owner：USART3/UART4 被别的模块抢走时要停手 */
#include "zigbee.h"                 /* 只为 ZIGBEE_USER_MAX：ZigBee 单帧 64 字节上限 */
#include "json_util.h"
#include "pwm_light.h"              /* 网关 led 控制的是 PA0 可调灯（TIM2_CH1） */
#include <stdlib.h>                 /* strtol：下行亮度百分比 */

/* ==================== 角色名 ==================== */

const char *Role_Name(void)
{
#if APP_ROLE_NODE1
    return "NODE1";
#elif APP_ROLE_NODE2
    return "NODE2";
#else
    return "GATEWAY";
#endif
}

/* ==================== 上行出口（链路无关） ==================== */

/**
  * 函    数：把一帧 JSON 交给当前占着 USART3 的链路（LoRa 或 ZigBee）
  * 参    数：json 已组好的报文
  * 返 回 值：true = 已交给驱动（入队成功）
  * 说    明：以前这里硬编码 LoRa，`link select zigbee` 之后自动上报会全丢。
  *           现在按 RadioLink 的 owner 自动选路：切到谁就发谁，现场不用改代码。
  */
static bool role_uplink(const char *json)
{
    rl_mod_t m;
    uint16_t n;

    if (json == NULL)
    {
        return false;
    }
    n = (uint16_t)strlen(json);
    if (n == 0U)
    {
        return false;
    }

    m = RadioLink_Owner(RL_SLOT_LORA_ZIGBEE);
    if (m == RL_MOD_NONE)
    {
        printf("[TX] no link owner, drop\r\n");
        return false;
    }
    if ((m == RL_MOD_ZIGBEE) && ((uint32_t)n > (uint32_t)ZIGBEE_USER_MAX))
    {
        printf("[TX] zigbee %u>%u, drop\r\n", (unsigned)n, (unsigned)ZIGBEE_USER_MAX);
        return false;
    }
    /* 必须先 ready 再入队：Zigbee_Send 本身不判 ready，未入网时会静默堆在 8 深队列里，
       看起来"发送成功"其实一帧都没出去（审计 S4 记过这条）。 */
    if (!RadioLink_Ready(m))
    {
        printf("[TX] %s not ready, drop %s\r\n", RadioLink_ModName(m), json);
        return false;
    }
    if (RadioLink_Send(m, (const uint8_t *)json, n))
    {
        printf("[TX] %s %s\r\n", RadioLink_ModName(m), json);
        return true;
    }
    printf("[TX] %s not ready, drop %s\r\n", RadioLink_ModName(m), json);
    return false;
}

/* ==================== 采集节点 NODE1 ==================== */

#if APP_ROLE_NODE1

static uint32_t s_node1_report_ms;      /* 上次上报时刻 */
static uint32_t s_node1_ok;             /* 成功上报次数 */
static char     s_node1_json[LORA_JSON_MAX];

/* 温湿度取 ModuleBus(Modbus 从站 1)，光照/烟雾直接取 ADC 本地通道 */
static void node1_report(void)
{
    const sensor_data_t *d = Sensor_Data();
    char temp[8];
    char hum[8];
    uint16_t n;
    uint32_t lux;
    uint16_t smoke;
    bool have_air;

    /* 温湿度没读到过就发 "--"：官方也是没数据就上报默认值，平台只做展示 */
    have_air = (d != NULL) && ((d->valid_mask & SENSOR_VALID_AIR) != 0U);
    if (have_air)
    {
        /* 不用 "%.1f"：nano 库没编浮点格式化，会得到空串，平台侧 JSON 就缺字段 */
        Board_FmtFixed1(temp, (uint16_t)sizeof(temp), d->temp_c);
        Board_FmtFixed1(hum, (uint16_t)sizeof(hum), d->humi_pct);
    }
    else
    {
        (void)snprintf(temp, sizeof(temp), "%s", "--");
        (void)snprintf(hum, sizeof(hum), "%s", "--");
    }

    lux = Adc_Sensor_Lux();
    smoke = Adc_Sensor_SmokePpm();

    n = Json_BuildSensor(temp, hum, lux, smoke, s_node1_json, sizeof(s_node1_json));
    if (n == 0U)
    {
        printf("[ROLE] NODE1 build json fail\r\n");
        return;
    }

    if (role_uplink(s_node1_json))
    {
        s_node1_ok++;
    }
    else
    {
        printf("[ROLE] NODE1 tx busy, next\r\n");
    }
}

void Role_OnLoRaRx(const char *json, uint16_t len)
{
    /* 采集节点只上报；收到什么都忽略（官方节点也不处理下行） */
    (void)json;
    (void)len;
}

void Role_OnMqttDownlink(const char *json)
{
    (void)json;
}

void Role_OnAdcKey(uint8_t key_code)
{
    (void)key_code;
}

void Role_Init(void)
{
    printf("[ROLE] init NODE1 (采集节点)\r\n");

    Adc_Sensor_Init();          /* ADC1 三通道 DMA 连续扫描 + 校准 */
    Rs485Bus_Init();            /* UART5 总线仲裁：必须先于任何 RS485 使用者 */
    (void)Modbus_Init();        /* RS485 主站（内部经 rs485_bus 仲裁） */
    Sensor_Init();              /* 注册温湿度/继电器等从站 */

    LoRa_Init();                /* LoRa255 配置 + JSON 透传 */
    LoRa_SetRxHandler(Role_OnLoRaRx);

    printf("[ROLE] NODE1 report=%ums\r\n", (unsigned)ROLE_NODE_REPORT_MS);
}

void Role_Task(void)
{
    Adc_Sensor_Task();          /* 20ms 采样 → lux / ppm */
    Modbus_Poll();              /* RS485 主站状态机（非阻塞） */
    Sensor_Task();              /* 从站周期轮询 + 继电器 DI/DO 缓存 */

    /* USART3 被 ZigBee 抢走时 LoRa_Task 必须停：否则两个解析器吃同一串口缓冲 */
    if (RadioLink_Active(RL_MOD_LORA))
    {
        LoRa_Task();            /* 配置帧下发 / 收帧 / 发送队列 */
    }

    if (Timer_Expired(&s_node1_report_ms, ROLE_NODE_REPORT_MS))
    {
        node1_report();
    }
}

void Role_Print(void)
{
    const sensor_data_t *d = Sensor_Data();

    printf("[ROLE] %s lora=%s modbus_dev=%u tx_ok=%lu\r\n",
           Role_Name(), LoRa_StateStr(), (unsigned)MB_DEV_MAX,
           (unsigned long)s_node1_ok);
    printf("[ROLE] adc lux=%lu smoke=%uppm raw=%u/%u/%u mv=%u/%u/%u\r\n",
           (unsigned long)Adc_Sensor_Lux(), (unsigned)Adc_Sensor_SmokePpm(),
           (unsigned)Adc_Sensor_Raw(ADC_IDX_LUX),
           (unsigned)Adc_Sensor_Raw(ADC_IDX_SMOKE),
           (unsigned)Adc_Sensor_Raw(ADC_IDX_KEY),
           (unsigned)Adc_Sensor_Mv(ADC_IDX_LUX),
           (unsigned)Adc_Sensor_Mv(ADC_IDX_SMOKE),
           (unsigned)Adc_Sensor_Mv(ADC_IDX_KEY));
    if (d != NULL)
    {
        char t[12];
        char h[12];

        Board_FmtFixed1(t, (uint16_t)sizeof(t), d->temp_c);
        Board_FmtFixed1(h, (uint16_t)sizeof(h), d->humi_pct);
        printf("[ROLE] sensor valid=0x%02X temp=%s hum=%s relayDI=0x%X relayDO=0x%X\r\n",
               (unsigned)d->valid_mask, t, h,
               (unsigned)Sensor_RelayDI(), (unsigned)Sensor_RelayDO());
    }
    printf("[ROLE] json(last)=%s\r\n", s_node1_json[0] ? s_node1_json : "(none)");
}

int Role_SelfTest(void)
{
    int r;
    int failed = 0;

    printf("[ROLE] selftest NODE1\r\n");

    r = Json_SelfTest();
    printf("[ROLE]   json_util   %s (%d)\r\n", (r == 0) ? "PASS" : "FAIL", r);
    if (r != 0) { failed = 1; }

    r = Adc_Sensor_SelfTest();
    printf("[ROLE]   adc_sensor  %s (%d)\r\n", (r == 0) ? "PASS" : "FAIL", r);
    if (r != 0) { failed = 2; }

    r = Modbus_SelfTest();
    printf("[ROLE]   modbus      %s (%d)\r\n", (r == 0) ? "PASS" : "FAIL", r);
    if (r != 0) { failed = 3; }

    r = Sensor_SelfTest();
    printf("[ROLE]   sensor      %s (%d)\r\n", (r == 0) ? "PASS" : "FAIL", r);
    if (r != 0) { failed = 4; }

    r = LoRa_SelfTest();
    printf("[ROLE]   lora        %s (%d)\r\n", (r == 0) ? "PASS" : "FAIL", r);
    if (r != 0) { failed = 5; }

    printf("[ROLE] selftest %s\r\n", (failed == 0) ? "ALL PASS" : "HAS FAIL");
    return failed;
}

/* ==================== 电机节点 NODE2 ==================== */

#elif APP_ROLE_NODE2

static uint32_t s_node2_report_ms;
/* 上电状态与官方一致是 HOME（node/main.c:80）；若初值给 FAULT，
   第一圈主循环就会先往平台报一次"2 急停"。 */
static motor_stat_t s_node2_last_stat = MOTOR_STAT_HOME;
static char s_node2_json[LORA_JSON_MAX];

static void node2_report(motor_stat_t stat)
{
    uint16_t n;
    char val[8];

    (void)snprintf(val, sizeof(val), "%d", (int)stat);
    n = Json_BuildMotor(val, s_node2_json, sizeof(s_node2_json));
    if (n == 0U)
    {
        return;
    }
    (void)role_uplink(s_node2_json);
}

void Role_OnAdcKey(uint8_t key_code)
{
    switch ((adc_key_t)key_code)
    {
    case ADC_KEY_UP:    /* 机械回零 */
        printf("[ROLE] NODE2 key UP -> Home\r\n");
        (void)ServoMotor_Home();
        break;
    case ADC_KEY_DOWN:  /* 急停 */
        printf("[ROLE] NODE2 key DOWN -> Stop\r\n");
        (void)ServoMotor_Stop();
        break;
    case ADC_KEY_LEFT:  /* 绝对位置左端 */
        printf("[ROLE] NODE2 key LEFT -> pos %ld\r\n", (long)MOTOR_POS_LEFT);
        (void)ServoMotor_MoveAbs(MOTOR_POS_LEFT);
        break;
    case ADC_KEY_RIGHT: /* 绝对位置右端 */
        printf("[ROLE] NODE2 key RIGHT -> pos %ld\r\n", (long)MOTOR_POS_RIGHT);
        (void)ServoMotor_MoveAbs(MOTOR_POS_RIGHT);
        break;
    default:
        break;
    }
}

void Role_OnLoRaRx(const char *json, uint16_t len)
{
    char value[JSON_VAL_MAX];

    if ((json == NULL) || (len == 0U))
    {
        return;
    }

    /* 网关发来 {"cmd":"motor","value":"1"}，交给电机模块解析 "0"/"1"/"2"/"3" */
    if (Json_ParseMotorCmd(json, value, sizeof(value)))
    {
        printf("[ROLE] NODE2 rx motor value=%s\r\n", value);
        (void)ServoMotor_HandleValue(value);
        return;
    }

    printf("[ROLE] NODE2 rx ignore: %.*s\r\n", (int)len, json);
}

void Role_OnMqttDownlink(const char *json)
{
    (void)json;
}

void Role_Init(void)
{
    printf("[ROLE] init NODE2 (电机节点)\r\n");

    AdcKey_Init();              /* PC2 ADC 矩阵按键，50ms 复采 */
    Rs485Bus_Init();            /* UART5 总线仲裁：电机独占前必须先初始化 */
    ServoMotor_Init();          /* 0xFA 私有协议，经 rs485_bus 仲裁 */

    /* 官方节点上电序列（exp13-节点 main.c:66-84），原样照抄：
         0x82 模式 0x05（UART 总线模式）→ 0x90 回零方向0/速度100
         → 0x94 原点偏移 0xC640、模式 1、电流 0x0258 → 0x91 机械回零
       官方中间 delay_ms(150)；我们靠队列 + MOTOR_CMD_GAP_MS 节流，不阻塞。
       队列深度 4，正好塞满这 4 条，顺序执行。 */
    if (!ServoMotor_SetMode(0x05U))
    {
        printf("[ROLE] NODE2 queue full at SetMode\r\n");
    }
    if (!ServoMotor_HomeDirSpeed(0x00U, 0x0064U))
    {
        printf("[ROLE] NODE2 queue full at HomeDirSpeed\r\n");
    }
    if (!ServoMotor_HomeParam((int32_t)0xC640, 0x01U, 0x0258U))
    {
        printf("[ROLE] NODE2 queue full at HomeParam\r\n");
    }
    if (!ServoMotor_Home())
    {
        printf("[ROLE] NODE2 queue full at Home\r\n");
    }
    printf("[ROLE] NODE2 motor init: mode=05 home(dir0,sp100) origin=0xC640 then Home\r\n");

    LoRa_Init();
    LoRa_SetRxHandler(Role_OnLoRaRx);

    printf("[ROLE] NODE2 report=%ums\r\n", (unsigned)ROLE_MOTOR_REPORT_MS);
}

void Role_Task(void)
{
    uint8_t key;
    motor_stat_t stat;

    AdcKey_Task();
    key = (uint8_t)AdcKey_Get();      /* Get 会把事件取走，按住只报一次 */
    if (key != (uint8_t)ADC_KEY_NONE)
    {
        Role_OnAdcKey(key);
    }

    Rs485Bus_Poll();            /* 逐字节搬 UART5 → 判帧（电机应答靠它） */
    ServoMotor_Task();

    /* 串口槽位被抢走时让出：ZigBee 模式下 LoRa_Task 必须停 */
    if (RadioLink_Active(RL_MOD_LORA))
    {
        LoRa_Task();
    }

    /* 状态变化立刻回报；另外每 5s 兜底重报一次，防网关丢帧后状态不同步 */
    stat = ServoMotor_Status();
    if ((stat != s_node2_last_stat) ||
        Timer_Expired(&s_node2_report_ms, ROLE_MOTOR_REPORT_MS))
    {
        if (stat != s_node2_last_stat)
        {
            s_node2_last_stat = stat;
            printf("[ROLE] NODE2 status %s\r\n", ServoMotor_StatusStr());
        }
        node2_report(stat);
    }
}

void Role_Print(void)
{
    uint32_t tx, ack, err;

    ServoMotor_Stats(&tx, &ack, &err);
    printf("[ROLE] %s lora=%s motor=%s pos=%ld busy=%u\r\n",
           Role_Name(), LoRa_StateStr(), ServoMotor_StatusStr(),
           (long)ServoMotor_Position(), (unsigned)ServoMotor_Busy());
    printf("[ROLE] motor frame tx=%lu ack=%lu err=%lu key=%s\r\n",
           (unsigned long)tx, (unsigned long)ack, (unsigned long)err,
           AdcKey_Str(AdcKey_Peek()));
    printf("[ROLE] json(last)=%s\r\n", s_node2_json[0] ? s_node2_json : "(none)");
}

int Role_SelfTest(void)
{
    int r;
    int failed = 0;

    printf("[ROLE] selftest NODE2\r\n");

    r = Json_SelfTest();
    printf("[ROLE]   json_util   %s (%d)\r\n", (r == 0) ? "PASS" : "FAIL", r);
    if (r != 0) { failed = 1; }

    r = ServoMotor_SelfTest();
    printf("[ROLE]   servo_motor %s (%d)\r\n", (r == 0) ? "PASS" : "FAIL", r);
    if (r != 0) { failed = 2; }

    r = LoRa_SelfTest();
    printf("[ROLE]   lora        %s (%d)\r\n", (r == 0) ? "PASS" : "FAIL", r);
    if (r != 0) { failed = 3; }

    printf("[ROLE] selftest %s\r\n", (failed == 0) ? "ALL PASS" : "HAS FAIL");
    return failed;
}

/* ==================== 网关 GATEWAY ==================== */

#else

/* 网关缓存最近一帧节点数据：NODE1 一条、NODE2 一条，最多两条一起发 */
#define GW_NODE_SLOT_MAX    2U
#define GW_ITEM_MAX         JSON_BUF_SMALL

static char     s_gw_node[GW_NODE_SLOT_MAX][GW_ITEM_MAX];
static bool     s_gw_node_used[GW_NODE_SLOT_MAX];
static uint32_t s_gw_pub_ms;
static uint32_t s_gw_pub_ok;
static uint32_t s_gw_pub_err;

/* 把收到的节点 JSON 放进槽：同类型覆盖，不同类型占空槽 */
static void gw_store(const char *json)
{
    uint8_t i;
    uint8_t slot = GW_NODE_SLOT_MAX;

    for (i = 0U; i < GW_NODE_SLOT_MAX; i++)
    {
        if (s_gw_node_used[i] && (strcmp(s_gw_node[i], json) == 0))
        {
            return;                     /* 完全重复，忽略 */
        }
        if (!s_gw_node_used[i] && (slot == GW_NODE_SLOT_MAX))
        {
            slot = i;
        }
    }

    if (slot == GW_NODE_SLOT_MAX)
    {
        /* 槽满了：覆盖最老的（0 号），保证新数据不丢 */
        slot = 0U;
    }

    (void)snprintf(s_gw_node[slot], sizeof(s_gw_node[slot]), "%s", json);
    s_gw_node_used[slot] = true;
}

static void gw_publish(void)
{
    const char *items[GW_NODE_SLOT_MAX];
    uint8_t n = 0U;
    uint8_t i;
    char arr[JSON_BUF_GATEWAY];

    for (i = 0U; i < GW_NODE_SLOT_MAX; i++)
    {
        if (s_gw_node_used[i])
        {
            items[n++] = s_gw_node[i];
        }
    }

    if (n == 0U)
    {
        return;                         /* 还没有节点数据，不上报空数组 */
    }

    /* 官方 gw/lora.c 上报的是 [{"id":"Temp","value":"25.2"},...] 对象数组，
       平台按 id 取属性；早期用字符串数组，平台端解析不到任何属性。 */
    if (Json_BuildProperty(items, n, arr, sizeof(arr)) == 0U)
    {
        printf("[ROLE] GATEWAY build array fail\r\n");
        return;
    }

    if (!RadioLink_Active(RL_MOD_4G) || !Cell_Ready())
    {
        printf("[ROLE] GATEWAY cell %s, hold %u item(s)\r\n",
               Cell_StateStr(), (unsigned)n);
        return;
    }

    if (Cell_Publish(arr))
    {
        s_gw_pub_ok++;
        printf("[ROLE] GATEWAY tx %s\r\n", arr);
    }
    else
    {
        s_gw_pub_err++;
        printf("[ROLE] GATEWAY publish busy, retry next\r\n");
    }
}

/* 下行执行后把状态回传平台：官方 EC600M.c 在 led/com0 执行后回传
   [{"id":"led","value":"50"}] 这样的数组，平台控件状态才会跟着变。 */
static void gw_report_state(const char *id, unsigned value)
{
    char buf[JSON_BUF_SMALL];

    if (!RadioLink_Active(RL_MOD_4G) || !Cell_Ready())
    {
        return;
    }
    (void)snprintf(buf, sizeof(buf), "[{\"id\":\"%s\",\"value\":\"%u\"}]",
                   id, value);
    if (Cell_Publish(buf))
    {
        printf("[ROLE] GATEWAY state %s\r\n", buf);
    }
}

void Role_OnLoRaRx(const char *json, uint16_t len)
{
    if ((json == NULL) || (len == 0U))
    {
        return;
    }
    printf("[ROLE] GATEWAY rx %.*s\r\n", (int)len, json);
    gw_store(json);

    /* 官方是"收到一帧就发一帧"，不是攒 5s 批量：平台侧节点数据刷新才跟得上。
       5s 定时器保留作兜底（4G 未就绪时先缓存，连上后补发）。 */
    if (Cell_Ready())
    {
        gw_publish();
    }
}

static void Role_ApplyDownlink(const char *json)
{
    char led[JSON_VAL_MAX];
    char com0[JSON_VAL_MAX];
    char motor[JSON_VAL_MAX];
    bool any;

    if (json == NULL)
    {
        return;
    }

    led[0] = '\0';
    com0[0] = '\0';
    motor[0] = '\0';

    any = Json_ParseDownlink(json, led, com0, motor, sizeof(led));
    if (!any)
    {
        printf("[ROLE] GATEWAY downlink unknown: %s\r\n", json);
        return;
    }

    if (led[0] != '\0')
    {
        /* 官方语义：led 是"可调灯亮度"0~100（EC600M.c 里 TIM_SetCompare1(TIM2, 100-b)*10），
           不是开关量，也不是板载 LED。本工程的可调灯就是 PA0/TIM2_CH1。 */
        long br = strtol(led, NULL, 10);
        uint8_t pct;

        if (br < 0L)
        {
            br = 0L;
        }
        if (br > 100L)
        {
            br = 100L;
        }
        pct = (uint8_t)br;
        PwmLight_Set(pct);
        printf("[ROLE] GATEWAY downlink led=%u%%\r\n", (unsigned)pct);

        /* 官方回传执行结果，平台开关状态才闭环 */
        gw_report_state("led", pct);
    }

    if (com0[0] != '\0')
    {
        /* 官方语义：com0 "1" = 吸合（ON），"0" = 断开 */
        bool on = (com0[0] == '1');
        bool accepted = Sensor_RelayWrite(0U, on);

        /* 写队列满/RS485 忙时不能上报"意图态"：平台会显示已开关而继电器没动。
           官方例程是"写 → 读回 DO → 报读回值"，这里至少做到失败时报读回值并留日志。 */
        if (!accepted)
        {
            /* Sensor_RelayReadDO() 只是"提交一次读事务"，拿不到电平；缓存值要靠 Sensor_RelayDO() */
            bool actual = Sensor_RelayDO();

            printf("[ROLE] GATEWAY com0=%s write busy, DO still %s\r\n",
                   on ? "ON" : "OFF", actual ? "ON" : "OFF");
            gw_report_state("com0", actual ? 1U : 0U);
        }
        else
        {
            printf("[ROLE] GATEWAY downlink com0=%s (relay %s)\r\n",
                   com0, on ? "ON" : "OFF");
            gw_report_state("com0", on ? 1U : 0U);
        }
    }

    if (motor[0] != '\0')
    {
        /* 电机命令转发给电机节点，网关自己不驱动电机 */
        char cmd[48];
        uint16_t cn = Json_BuildMotorCmd(motor, cmd, (uint16_t)sizeof(cmd));

        /* 走 role_uplink 而不是 LoRa_SendMotorCommand：切到 ZigBee 后也要能转发 */
        if ((cn != 0U) && role_uplink(cmd))
        {
            printf("[ROLE] GATEWAY forward motor=%s\r\n", motor);
        }
        else
        {
            printf("[ROLE] GATEWAY motor fwd busy, drop\r\n");
        }
    }
}

/* 把回调给的原始负载拷成 C 字符串：含 0x00 或超长都当非法帧丢掉 */
static bool role_rx_copy(const uint8_t *data, uint16_t len, char *out, uint16_t cap)
{
    uint16_t i;

    if ((data == NULL) || (len == 0U) || (cap == 0U))
    {
        return false;
    }
    for (i = 0U; i < len; i++)
    {
        if (data[i] == 0U)
        {
            return false;
        }
        if (i + 1U >= cap)
        {
            return false;
        }
        out[i] = (char)data[i];
    }
    out[i] = '\0';
    return true;
}

/* WiFi/BLE/NB：平台经这三路下发的也是 JSON 文本，与 4G 下行同一套执行逻辑。
   注意回调在各自模块的任务里跑，会阻塞几十毫秒（继电器 Modbus 写），但不会进中断。 */
static void Role_OnLinkDownlink(const uint8_t *data, uint16_t len)
{
    char buf[JSON_BUF_SMALL];

    if (!role_rx_copy(data, len, buf, (uint16_t)sizeof(buf)))
    {
        printf("[ROLE] GATEWAY downlink drop %u bytes\r\n", (unsigned)len);
        return;
    }
    Role_ApplyDownlink(buf);
}

/* ZigBee 0x82 上报：节点上行的是传感器 JSON，与 LoRa 收帧同路处理 */
static void Role_OnZigbeeRx(const uint8_t *data, uint16_t len)
{
    char buf[JSON_BUF_SMALL];

    if (!role_rx_copy(data, len, buf, (uint16_t)sizeof(buf)) || (buf[0] != '{'))
    {
        printf("[ROLE] ZIGBEE rx non-json drop %u bytes\r\n", (unsigned)len);
        return;
    }
    printf("[ROLE] ZIGBEE rx %s\r\n", buf);
    gw_store(buf);
    if (Cell_Ready())
    {
        gw_publish();
    }
}

void Role_OnMqttDownlink(const char *json)
{
    Role_ApplyDownlink(json);
}

void Role_OnAdcKey(uint8_t key_code)
{
    (void)key_code;
}

void Role_Init(void)
{
    printf("[ROLE] init GATEWAY (网关)\r\n");

    LoRa_Init();                    /* 收节点数据 */
    LoRa_SetRxHandler(Role_OnLoRaRx);

    /* 网关也要跑本地 RS485：平台下发的 com0 要真正写继电器（官方 gw 主循环
       里 DI_DO/继电器是与 4G 并行轮询的，之前只在 EN_4G_LORA_485 分支里初始化，
       那条分支默认关，导致 0x10 帧永远发不出去）。 */
    Rs485Bus_Init();
    Modbus_Init();
    Sensor_Init();

    Cell_Init();                    /* 4G/MQTT（EC600M） */
    Cell_SetDownlink(Role_OnMqttDownlink);

    /* 新三路（WiFi/BLE/NB）与 ZigBee 的接收回调必须在这里挂上：
       驱动只用 s_rx_cb 往外递数据，不挂就是"收得到、全丢"。 */
    RadioLink_SetRxHandler(RL_MOD_WIFI, Role_OnLinkDownlink);
    RadioLink_SetRxHandler(RL_MOD_BLE, Role_OnLinkDownlink);
    RadioLink_SetRxHandler(RL_MOD_NB, Role_OnLinkDownlink);
    RadioLink_SetRxHandler(RL_MOD_ZIGBEE, Role_OnZigbeeRx);

    printf("[ROLE] GATEWAY pub=%ums\r\n", (unsigned)ROLE_GATEWAY_PUB_MS);
}

void Role_Task(void)
{
    Rs485Bus_Poll();                /* 逐字节搬 UART5 → 判帧 */
    Modbus_Poll();                  /* 继电器 DI/DO 轮询 + 平台写命令 */
    Sensor_Task();                  /* 解析继电器状态、写队列推进 */

    /* 网关两个槽位都可能被换掉（ZigBee / NB），换掉就得让出串口 */
    if (RadioLink_Active(RL_MOD_LORA))
    {
        LoRa_Task();
    }
    if (RadioLink_Active(RL_MOD_4G))
    {
        Cell_Task();
    }

    if (Timer_Expired(&s_gw_pub_ms, ROLE_GATEWAY_PUB_MS))
    {
        gw_publish();
    }
}

void Role_Print(void)
{
    printf("[ROLE] %s lora=%s cell=%s pub_ok=%lu pub_err=%lu\r\n",
           Role_Name(), LoRa_StateStr(), Cell_StateStr(),
           (unsigned long)s_gw_pub_ok, (unsigned long)s_gw_pub_err);
    printf("[ROLE] gw slot0=%s\r\n", s_gw_node_used[0] ? s_gw_node[0] : "(empty)");
    printf("[ROLE] gw slot1=%s\r\n", s_gw_node_used[1] ? s_gw_node[1] : "(empty)");
    printf("[ROLE] lora info=%s\r\n", LoRa_Info());
}

int Role_SelfTest(void)
{
    int r;
    int failed = 0;

    printf("[ROLE] selftest GATEWAY\r\n");

    r = Json_SelfTest();
    printf("[ROLE]   json_util   %s (%d)\r\n", (r == 0) ? "PASS" : "FAIL", r);
    if (r != 0) { failed = 1; }

    r = LoRa_SelfTest();
    printf("[ROLE]   lora        %s (%d)\r\n", (r == 0) ? "PASS" : "FAIL", r);
    if (r != 0) { failed = 2; }

    r = Cell_SelfTest();
    printf("[ROLE]   cell        %s (%d)\r\n", (r == 0) ? "PASS" : "FAIL", r);
    if (r != 0) { failed = 3; }

    printf("[ROLE] selftest %s\r\n", (failed == 0) ? "ALL PASS" : "HAS FAIL");
    return failed;
}

#endif /* APP_ROLE_* */
