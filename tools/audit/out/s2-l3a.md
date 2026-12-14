# L3a 总线/协议/JSON 工具 审计结论

审计范围：`Application/Middle/Modbus/{modbus_rtu,rs485_bus}.c/.h`、`Application/Middle/LoRa/lora.c/.h`、
`Application/Middle/Json/json_util.c/.h`、`Application/Middle/Key/Key.c/.h`，以及交叉引用到的
`Application/BSP/Uart/uart_app.c`、`Application/BSP/Sensor/sensor.c`、`Application/BSP/Motor/servo_motor.c`、
`Application/App/Role/role.c`、`Core/Src/{usart,gpio}.c`、`STM32F103XX_FLASH.ld`。

方法：逐行读源码；Modbus 的 10 条自检参考帧用 Python 独立复算 CRC（不复用工程代码）；LoRa 8 帧配置表与官方
255mesh 源码逐字节比对；例程为 GBK，以 `gb18030` 转码后读。

**总体结论**：Modbus 链路（CRC、帧格式、分帧、超时）实现正确，未发现 P0；LoRa 配置阶段"发了不等确认"是
功能面最大隐患；JSON 侧有一处绕过自身长度/深度保护的真实越界风险（P0）。本层共 **P0×1、P1×5、P2×9**。

---

## 一、问题清单（按级别排序）

| 编号 | 级别 | 位置(file:func:line) | 现象 | 后果 | 证据/复现 | 建议修法 |
|---|---|---|---|---|---|---|
| L3A-01 | **P0** | `json_util.c:Json_BuildProperty:885`、`json_util.c:Json_ParseDownlink:969` | 直接调 `cJSON_ParseWithOpts(x, NULL, 1)`，**绕过** `json_object_root()` 的长度与深度校验 | 深嵌套/超长 JSON 触发 cJSON 递归解析；本工程 `_Min_Stack_Size=0x400`（1KB），约 20 层数组嵌套即栈溢出 → 硬 fault/复位 | 保护实现于 `json_util.c:321` `if ((len == 0U) \|\| (len >= (size_t)JSON_IN_MAX)) return -1;` 与 `json_util.c:325` `json_depth_ok(json, JSON_MAX_DEPTH=8)`；`json_util.c:1287-1292` 的自检还专门断言"10 层嵌套解析前就该被挡下"，说明保护是设计意图，而 :885/:969 是漏用。触发源：网关 MQTT 下行 → `Role_OnMqttDownlink` → `Json_ParseDownlink`；LoRa 节点帧同样入此路径 | 两处改用 `json_object_root()`（已含长度+深度+必须为 object）；`_Min_Stack_Size` 同时提到 0x800 |
| L3A-02 | P1 | `lora.c:lora_cfg_poll:216-258` | 8 帧配置**只发一次、不校验模块回显**；`Timer_Timeout(&info_tick, LORA_INFO_TIMEOUT_MS=3000)` 到点无条件把状态强置 READY | 配置帧丢失（模块上电未就绪、UART 首字节被吞）时静默带着旧参数（错频率/信道/速率/网络 ID）入网，`LoRa_Ready()` 仍报 true，`LoRa_SendJson()` 报成功 → 全网收不到数据且无任何错误上报 | `lora.c:221` 只按 `Timer_Expired(&cfg_tick, LORA_CFG_GAP_MS)` 推进、`lora.c:252` 到点直接转 READY；官方同功能 `lora.c:107-139 send_command_and_receive_response()` 对每帧 `memcmp` 回显、`MAX_RETRIES=100`、`TIMEOUT=100` | 每帧校验回显（`AT+WLR` 原样回显）；失败重试 N 次，超限置 `LORA_ST_ERROR` 而非 READY |
| L3A-03 | P1 | `uart_app.c:Uart_Write:370` | `HAL_UART_Transmit(huart, buf, len, UART_TX_TIMEOUT)`，`UART_TX_TIMEOUT=1000`ms，同步阻塞 | 单次发送最坏阻塞 1s ≈ TPL5010 看门狗周期（主循环任一圈 >1s 复位）；`_write()` 用 `0xffff`（约 65s）更危险。串口侧任何异常（对端无流控、TXE 异常）都变成看门狗复位循环，且复位后现象与"配置失败"不可区分 | `HAL_UART_Transmit` 是轮询等待 TXE/TC 的同步实现；`uart_app.c:370` 直调 | 超时降到 20~50ms；或改 `HAL_UART_Transmit_IT`+发送队列（与现有 `Rs485Bus_Poll` 的收发解耦一致） |
| L3A-04 | P1 | `rs485_bus.h:40` `#define RS485_DISCARD_ECHO 0` | 宏值为 0，但 `rs485_bus.h:19`、`:105` 的注释写"1=丢弃本地回声（默认）"，`rs485_bus.c:194 #if RS485_DISCARD_ECHO` 整段丢弃逻辑因此不编译 | 若板载收发器把 TX 回送到 RX（本工程**无 DE 引脚**，`Core/Src/usart.c:246-252` 只有 PC12(TX)/PD2(RX)，即依赖硬件自动方向电路），则请求帧回声与从站应答在同一 T35 窗口内首尾相接 → `Rs485Bus_TakeResponse` 交出的长度不符 → `Modbus_ParseRead` CRC 失败 → **所有 Modbus 事务全失败** | 回声与应答间隔仅从站响应时间（典型 1~10ms < T35=20ms），20ms 静默窗口无法切开两帧 | 上板实测 RX 是否见自己发的字节；若见，把宏改 1（`s_echo_pat` 比对逻辑已在 `rs485_bus.c:36` 备好）并修正注释 |
| L3A-05 | P1 | `json_util.c:885`、`:969`、`json_serialize:369-395` | 全链路用 cJSON（`cJSON_malloc/cJSON_free` → `malloc/free`），且 cJSON 解析本身是递归实现 | 违反简报硬约束 7"裸机禁用 malloc/free、递归"。`sysmem.c:_sbrk` 上限为 `_estack-_Min_Stack_Size`，堆涨到距 RAM 顶 1KB 处才 ENOMEM，堆栈相撞无检测；每帧解析/序列化 5~15 次 malloc/free，长期运行有碎片风险（小对象尺寸集中，实际碎片率低） | `json_util.c:369` `json_serialize()` 内 `cJSON_PrintUnformatted` → 每次建树/删树各 N 次分配；`json_object_root()` 也是 cJSON | 明确记录该偏离并在报告/README 声明；或改静态 arena 分配器（cJSON 支持重定义 hook） |
| L3A-06 | P2 | `modbus_rtu.c:Modbus_ParseRead:143-187` | 不校验应答的功能码字节（只比地址与 CRC）；异常分支只认 `0x83`，不校验 `n==5`，也不读异常码 | 对 `0x04` 从站，异常应答为 `0x84`，会被当成长度/CRC 错（`MB_ERR_CRC`），错误分类失真；`0x06/0x10` 写应答的解析路径同类问题 | `modbus_rtu.c:143` 起的校验顺序：地址 → 长度 → CRC，无功能码字段比对 | 比对 `rsp[1] == (req_func | 0x80)` 收异常；异常分支校验 `n==5` 并把 `rsp[2]` 存入 `mb_exc_code` 供上层读 |
| L3A-07 | P2 | `modbus_rtu.c:Modbus_AddDevice:264-278` | 不校验 `count*2+5 <= MB_RESP_MAX(80)`，不查重复地址/重叠寄存器区间，`MB_DEV_MAX=10` 满时返回错误但调用方未强判 | 若将来注册 `count>37` 的设备，`s_rsp[80]` 装不下应答 → `Modbus_ParseRead` 判长度不符（安全失败，不越界，因为 :467 传入的是实收长度）；重复地址会让同一从站被轮询两次，总线负载翻倍 | `modbus_rtu.h:40` `MB_RESP_MAX 80`、`:37` `MB_DEV_MAX 10`；当前实际注册量：NODE1=1 个（air, 0x01/0x0000/2 寄存器）、GATEWAY=2 个（DI 0x012C/4、DO 0x014C/4），远未触顶 | 注册时拒绝 `count*2+5 > MB_RESP_MAX` 与重复 (addr,reg) 组合 |
| L3A-08 | P2 | `modbus_rtu.c:Modbus_Busy:300-303` | `return (s_st != MB_ST_IDLE);` 只看在途事务，不含写队列非空 | 上层若用 `Modbus_Busy()` 判"总线空闲"来决定是否提交电机命令，可能撞上排队中的写事务（`s_wr_cnt>0`） | `modbus_rtu.c:302`；写队列推进在 `:490-500` | 改为 `s_st != MB_ST_IDLE \|\| s_wr_cnt > 0` |
| L3A-09 | P2 | `rs485_bus.c:Rs485Bus_Send:178` | 形参 `timeout_ms` 被 `(void)timeout_ms;` 丢弃，函数体不使用 | 调用方传的超时语义无效（实际不阻塞、只入缓冲），接口契约与实现不符，后续维护者易误判 | `rs485_bus.c:178` | 删形参或真正实现等待（建议改注释声明"非阻塞"） |
| L3A-10 | P2 | `rs485_bus.c:Rs485Bus_Poll:61-114` | `s_rx_len >= RS485_RX_MAX(80)` 后停止收字节，直到下一次 `Rs485Bus_Acquire` 清缓冲；期间 `Uart_Available()` 持续非 0 | `Rs485Bus_Acquire()` 的"接收缓冲必须为空"前置条件延后满足，一次总线占用可能多等一圈主循环（毫秒级，非死锁） | `rs485_bus.c:92` `if (s_rx_len < RS485_RX_MAX)`；`:139`/`:232` 的占用条件 | 满时直接丢弃后续字节（已在做）并在 `Acquire` 中把"满"视同"可清"，避免空转 |
| L3A-11 | P2 | `lora.c:LoRa_SendJson:655` | `q_cnt >= LORA_TXQ_DEPTH(2)` 返回 false，`role.c:110-113` 只打 `"NODE1 tx busy, next"` 丢弃该样本 | 上报周期 5s、发送耗时 4.5ms，队列几乎不可能满；但一旦满，采样数据静默丢失且无计数统计 | `lora.c:41 LORA_TXQ_DEPTH 2U`；`role.c:110` | 增加 `LoRa_GetStats(tx_drop)` 计数，或队列满时覆盖最旧样本 |
| L3A-12 | P2 | `Key.c:Key_Check:30-41` | `Key_Check(uint8_t n, ...)` 无 `n < KEY_COUNT` 保护；且**全工程 0 个调用点**（只有 TIM2 每 1ms 调 `Key_Tick()`） | Key 五态状态机是死代码；若 cli/role 后续接入并传错 n，越界读 `Key_Flag[2]` 之后的 RAM | `Key_Flag[KEY_COUNT]` 仅 2 元素；`grep "Key_Check("` 只命中定义 | 加 `if (n >= KEY_COUNT) return 0;`；若确定不用则删除模块以免误导 |
| L3A-13 | P2 | `lora.c` / `role.c:Role_OnLoRaRx`（网关） | 网关收到节点 JSON 后**不回** `{"ack":"ok"}` | 官方网关每帧回 ACK（官方 `lora.c:628` `Module_send_data_MESH("{\"ack\":\"ok\"}")`）；节点侧现在不依赖 ACK 故无功能损失，但未来若加"链通判定/重传"会误判 | 官方网关源码同下；本工程 `Role_OnLoRaRx` 解析后直接上报 | 补齐 ACK，或在报告中明确"不实现 ACK" 为设计决策 |
| L3A-14 | P2 | `lora.c:17` 注释 vs 实现 | 注释写"最坏 4.6s 后 READY"（8 帧×200ms+3s 超时），实测最坏 ≈ 8×200ms + 3000ms = 4.6s，与注释一致；但注释未提"配置失败也照样 READY" | 注释与实际语义（无确认）不符，属误导性注释 | `lora.c:17`、`:45`、`:252` | 补注释"不校验回显，超时即视为完成" |

---

## 二、一致性对照（与官方例程）

| 模块 | 档 | 例程依据(file:line) | 说明 |
|---|---|---|---|
| Modbus CRC16 | **一致** | `实验8-STM32驱动RS485传感器实验/USER/main.c:14` | 多项式 0xA001、初值 0xFFFF、低字节先发。用 Python 独立复算本工程 10 条自检向量全部命中：air `01 03 0000 0002 → C4 0B`（与例程 `Read_Humiture_CMD[8]` 逐字节相同）、light `02 03 0002 0002 → 65 F8`、co2 `03 03 0002 0001 → 24 28`、o2 `04 03 0002 0001 → 25 9F`、press `05 03 0000 0001 → 85 8E`、pm `06 03 0002 0002 → 64 7C`、di `01 03 012C 0004 → 84 3C`、do `01 03 014C 0004 → 84 22`、relay-on `01 10 014C 0001 02 0001 → 79 5C`、relay-off `…0000 → B8 9C` |
| 0x03/0x04 读请求帧 | 一致 | 同上 `main.c:14` | 8 字节 `addr 03 reg_hi reg_lo cnt_hi cnt_lo crc_lo crc_hi`，与本工程 `Modbus_BuildReadReq` 同构 |
| 0x03 应答解析 | **等价**（需论证） | 同上 `main.c:88-95` | 例程 `Tem_value = UART4_RX_BUF[3]<<8 \| UART4_RX_BUF[4]`，**不校验地址/功能码/字节数/CRC**，且 `main.c:95 if(Tem_value > 0)` 只处理正温（负温 0xFFxx 会当 0 打印）。本工程 `Modbus_ParseRead` 校验 地址 + 长度 `n==5+2*count` + CRC，`sensor.c` 按 int16 解释。等价性论证：对**合法**从站应答，两者取出的数据字节完全相同（均取 `rsp[3..4]`，本工程无字节调序）；对**非法/噪声**帧，例程输出错误值、本工程返回 `MB_ERR_*` 并跳过 → 本工程是例程的超集，属"推翻例程的疏漏"，依据 Modbus over Serial Line V1.02 §2.5.2（应答长度由字节数字段决定）|
| 分帧机制 | 等价 | 同上 `main.c:80-81` | 例程用 `Flag_Uart4_Receive && !Count_Timer3_value_UART4_receive_timeout`（TIM3 100ms 超时）；本工程用 `RS485_T35_MS=20`ms 静默分帧（`rs485_bus.c:107`）。等价性论证：9600bps 下 3.5 字符 = 3.65ms，T35 取标准值 20ms（文献建议 >3.5 字符且 < 从站响应间隔）；只要从站响应延迟 >20ms 两帧必被切开，而 Modbus 从站响应延迟典型 1~10ms 会与请求帧粘连——这正是 L3A-04 要上板确认的点 |
| 多从站轮询 | 差异（例程无此能力） | 例程为单从站固定帧 | 例程每 5s 发一次固定帧；本工程 10 槽设备表 + 轮询状态机 + 写事务插队。属能力增强，非回归 |
| RS485 方向控制 | 一致（都无 DE） | `实验8…/main.c`（UART4 直连，无 DE 引脚） | 本工程 `Core/Src/usart.c:243-252` 仅 PC12/PD2，`gpio.c`/`main.h` 96 个引脚宏中无 485 方向脚 → 硬件自动方向。与例程一致，但 `RS485_DISCARD_ECHO` 误设见 L3A-04 |
| LoRa 8 帧配置表 | **一致（逐字节）** | 官方 `10_实验10-…-网关/HARDWARE/LORA/lora.c:35,37,39,41,43,45,47` | 网络 ID `41 54 57 52 05 12 00 00 00 0D`（=0x000000）、频段 433M `…03 2E 00 0D`、信道 1 `…03 04 07 0D`、速率 62.5k `…03 3E 00 0D`、功率 22dBm `…03 00 1B 0D`、功能状态、回环 `…03 1D FF 0D`，本工程 `lora.c:59-90` 的 `s_cfg_tab` 与官方字节**逐一相同**。注意官方 `lora.c:35` 注释写"设置网络 ID：000001"但字节是 000000 —— **本工程以字节为准取 0x000000 是对的，官方注释是错的**（节点/网关必须同网段，000000 即全同） |
| LoRa 配置时序 | **差异** | 官方 `lora.c:95-139` | 官方每帧 `memcmp` 回显 + `MAX_RETRIES=100` × `Delay_time_ms(100)`，失败即停；本工程零 delay、每 200ms 一帧、不回显、3s 后强行 READY（见 L3A-02）。**这是本层最大行为差异** |
| LoRa 网络识别 | 一致 | 官方 `lora.c:53,75` | `ATCI` 查询、判 `"ATCI-"` 5 字节前缀；本工程同 |
| 网关上行 JSON 字段 | 一致 | 官方 `lora.c:591-628` + 官方 `node/main.c:302-313`（本工程 `json_util.c:5` 注释已标注） | 字段名与顺序 `{"Temp":"…","Hum":"…","ILL":"…","SMOKE":"…"}`，值全为字符串；`json_util.c:611-614` 完全相同 |
| 网关 ACK | 差异 | 官方 `lora.c:628` | 官方每帧回 `{"ack":"ok"}`，本工程不回（L3A-13） |
| 浮点格式化 | 一致（规避） | 简报硬约束 1 | `json_util.c:94-171 json_number_to_str` 自实现定点化（最多 6 位小数、去尾零），`board.c:287-311 Board_FmtFixed1` 用 `%s%ld.%ld`；**全工程 grep 无任何 `%f`/`%.1f` 实际调用**（4 处命中均在注释里：`role.c:78`、`cli.c:1212`、`board.c:283`、`json_util.c:90`）。符合 nano 库约束 |
| `$D` 帧 | 已作废 | `lora.c:4` | 注释明确"2026-12-12 整体重写，作废旧「E22 透传 + $D ASCII 帧」实现"，全工程无 `$D`，无需核对 |

---

## 三、时间预算

波特率：USART1/2/3 = 115200（调试/ESP/LoRa），UART5 = 9600（RS485）。单字节时间 9600→1.042ms、115200→86.8µs。
下表为**单次调用**最坏值（`HAL_UART_Transmit` 为同步轮询，耗时≈字节数×单字节时间+开销）。

| 函数 | 最坏路径 | 估算耗时 | 是否超 2ms / 1s |
|---|---|---|---|
| `Rs485Bus_Send`（Modbus 8B 帧）| 8×1.042ms | **8.4ms** | 超 2ms / 不超 1s |
| `Rs485Bus_Send`（电机 16B 帧）| 16×1.042ms | **16.7ms** | 超 2ms / 不超 1s |
| `Modbus_Poll`（单圈启动一次读/写）| 缓冲拷贝 + 一次 `Rs485Bus_Send` | 8.4~16.7ms | 超 2ms / 不超 1s |
| `Modbus_Poll`（单圈仅判超时/收应答）| 几次比较 + `TakeResponse` 拷贝 80B | **<20µs** | 否 |
| `lora_cfg_poll`（单圈推一帧）| 10B×86.8µs | **0.9ms** | 否 |
| `LoRa_SendJson`（52B JSON）| 52×86.8µs | **4.5ms** | 超 2ms / 不超 1s |
| `Json_BuildSensor`+`json_serialize` | cJSON 建 5 节点+打印 52B（估算，未上板） | <1ms | 否 |
| `Rs485Bus_Poll` | memcpy ≤80B + 时间戳比较 | <15µs | 否 |
| `Key_Tick` | 5 态 switch + GPIO 读 | <5µs | 否 |
| **主循环任意一圈最坏** | 一次 Modbus 发帧 + 一次 LoRa 发帧（同圈）| ≈ **13~21ms** | 远小于 1s，安全 |
| **阻塞上限（异常路径）** | `HAL_UART_Transmit` 超时 `UART_TX_TIMEOUT=1000ms` | **1000ms** | **等于看门狗周期 → 临界，见 L3A-03** |

结论：正常路径没有任何单次调用接近 1s 看门狗；简报"`Task()` 单次 < 2ms"这一条在 9600 波特率下**物理上不可能**
满足（一帧 8 字节就要 8.4ms），若不改 DMA/IT 发送，只能把口径改为"<20ms"。异常路径（串口挂死）恰好 1s，必须收紧。

---

## 四、状态机穷举

### 4.1 Modbus（`MB_ST_IDLE` / `MB_ST_WAIT`，`modbus_rtu.c:29-30`）

| 状态 × 事件 | 行为 | 是否停死 |
|---|---|---|
| IDLE × `Poll` 且无任务 | 立即返回 | 否（非阻塞，单圈 µs 级）|
| IDLE × `Poll` 且有写入队 | 优先取写（`:497 if (s_wr_cnt > 0U)`），`Acquire` 成功才发，失败回退队首 | 否 |
| IDLE × `Acquire` 被电机占用 | 不入 WAIT，下圈重试（总线仲裁） | 否 |
| WAIT × 未到 300ms | 直接返回 | 否 |
| WAIT × 收到完整帧 | `ParseRead` → 更新 ok/err 计数 → 释放总线 → IDLE | 否 |
| WAIT × 300ms 超时 | 记 err、释放总线、IDLE；**不重试**（靠下一轮轮询自然重发） | 否（无重试即无重试死循环）|
| WAIT × 半帧/乱码 | 依赖 `Rs485Bus` 的 T35 静默与 CRC 双保险；CRC 错则 err++ 后 IDLE，下圈重发 | 否（无需显式重同步，缓冲在每次 `Acquire` 清空）|
| 任意 × `Modbus_WriteRegs` 队列满(4) | 返回错误，上层 `sensor.c` 打日志 | 否 |
| 写优先 × 连续写 | 每次写都要等应答/300ms 超时，队列深度 4 → 读最坏退化为 4×300ms=1.2s 一次 | 否（不会无限饿死，但读周期会被拉长）|

### 4.2 LoRa（IDLE → CONFIG → WAIT_INFO → READY，`lora.c:212-258`）

| 状态 × 事件 | 行为 | 是否停死 |
|---|---|---|
| CONFIG × `Timer_Expired(cfg_tick,200ms)` | 推一帧，`cfg_idx++`，到 8 帧转发 `ATCI`、记 `info_tick` | 否 |
| WAIT_INFO × 收到 `ATCI-` | 解析网络/频段/速率 → READY | 否 |
| WAIT_INFO × `Timer_Timeout(info_tick,3000)` | **强置 READY（不判成败）** | 否，但见 L3A-02 |
| READY × `LoRa_SendJson` 队列满 | 返回 false | 否 |
| 任意 × `LoRa_Init` 重入 | `:595 cfg_tick` 回拨一个间隔立即到期 | 否 |

### 4.3 RS485 总线所有权（`RS485_OWNER_NONE/MODBUS/MOTOR`）

| 状态 × 事件 | 行为 | 是否停死 |
|---|---|---|
| NONE × `Acquire(MODBUS)` | 要求 `Uart_Available()==0`（无残渣）→ 清缓冲、置 owner | 否；残渣时下圈再试（L3A-10 会多等一圈）|
| MODBUS × `Acquire(MOTOR)` | 拒绝，返回忙碌 | 否 |
| MODBUS × `Release` | 置 NONE、`s_sent` 清 | 否 |
| 同任务重入 `Acquire` | 返回"已持有"错误码，**不阻塞** → **无死锁**（全工程无嵌套 Acquire 调用点：`modbus_rtu.c:408/396`、`servo_motor.c:473` 各自独立）| 否 |
| 任意 × `Rs485Bus_Abort` | 无条件释放（电机急停抢占用，`servo_motor.c:591-601`）| 否 |
| 0xFA 电机 vs Modbus 仲裁 | 二者共用 `RS485_NET` 时间片，谁先 Acquire 谁发；电机 `MOTOR_ACK_DEADLINE_MS` 内等不到回 `MOTOR_ST_RETRY_WAIT` 重发 2 次后进 FAULT | 否（有上限）|

> 补充事实：实机固件里 **NODE2 不注册任何 Modbus 设备且 `role.c` 的 NODE2 分支不调 `Modbus_Poll`**，
> 所以"0xFA 电机与 Modbus 抢总线"这条仲裁逻辑在现有构建配置下**没有实际执行路径**，属防御性代码。

### 4.4 Key（S0~S4 五态，`Key.c`）

| 状态 × 事件 | 行为 | 是否停死 |
|---|---|---|
| 任意 × `Key_Tick` 1ms | 消抖计数推进 | 否 |
| `Key_Check` | **无调用者**，死代码 | 否（因为不跑）|

---

## 五、必须上板确认

1. **RS485 接收端是否看到自己发送的回声**（决定 L3A-04 是 P1 还是无害）：示波器/逻辑分析仪抓 PD2，或临时把 `RS485_DISCARD_ECHO` 改 1 对比 Modbus 成功率。这是本层唯一"可能是 P0 级"的未决项——若板载是固定 DE=H 的 MAX485，则 RX 恒高阻、无回声，问题不存在；若是自动方向且回送，则所有 Modbus 读全废。
2. **LoRa 模块冷启动到能正确响应 `AT+WLR` 需要多久**（决定 200ms 帧间隔是否够、L3A-02 的实际触发率）。
3. `Board_FmtFixed1` 在温度 -40℃ 时的输出（`temp[8]` 是否够，-40.0 为 5 字符安全，但量程若扩到 -3200000 会截断）。
4. 堆实际峰值：cJSON 单帧峰值 + 队列（LoRa 2×153B + Modbus 10×设备表）总占用，建议实测 `_sbrk` 最高水位。
5. TPL5010 复位是否与"串口发送 1s"可复现关联（L3A-03）。

---

## 六、已核对无问题（逐个看过）

**Modbus**
- CRC16 modbus：多项式 0xA001（反射）、初值 0xFFFF、**低字节先发**，实现正确；10 条自检参考帧用 Python 独立复算全部命中（见二.1）。
- `s_req[96]` 对 0x10 写 8 寄存器最大帧 9+2×8=25 字节有充足余量；`s_rsp[MB_RESP_MAX=80]` 对 4 寄存器读应答 13 字节余量充足。
- 0x10 写帧字段顺序 `addr 10 reg_hi reg_lo cnt_hi cnt_lo byte_cnt data… crc` 正确，`byte_cnt == 2*count` 有校验。
- 从站地址范围未做 1~247 限制（未在 `AddDevice` 校验），但当前注册值 0x01 合法，且广播地址 0 未使用。
- 300ms 应答超时对 9600bps 足够（8B 帧 8.4ms + 从站处理 <10ms）。
- 半帧/粘包：无显式"找帧头重同步"代码，但 `Rs485Bus` 每次 `Acquire` 清缓冲 + T35 静默 + 长度/CRC 三重校验，等价于"整帧丢弃重来"，不会把半帧拼进下一帧。
- `Modbus_Poll` 确实非阻塞：任何分支都不 `while` 等、不 `HAL_Delay`；事务跨多圈（发帧→等 300ms→收帧）。

**RS485**
- 无 DE 引脚可审（硬件自动方向），与例程一致；`Rs485Bus_Acquire/Release/Abort` 语义清晰，无嵌套调用 → **无死锁**。
- 临界区：`Rs485Bus_Poll` 在中断外调用、`s_rx/s_rx_len` 仅在主循环读写（UART5 用 IT 模式收字节，`Uart_Available` 读 DMA/环形计数），无共享写冲突。

**LoRa**
- 8 帧配置表与官方逐字节一致（含网络 ID 0x000000；官方注释"000001"是官方 bug）。
- `LORA_CFG_FRAME_MAX 10` 对最长帧 10 字节刚好；`lora_cfg_frame` 有 `idx >= LORA_CFG_FRAME_NUM` 保护。
- 帧间隔用 `Timer_Expired`（推进基准）而非 `Timer_Timeout`，语义正确（周期推进）；`info_tick` 用 `Timer_Timeout`（只判不推进），语义正确 → 全层无 `Timer_*` 混用。
- 发送队列 2 深度、环形 head/tail 取模正确，`LORA_JSON_MAX+1` 留了 `\0`。
- `LoRa_SendJson` 长度上限检查存在（超 `LORA_JSON_MAX` 返回 false），`snprintf` 目标缓冲尺寸匹配。
- `ATCI` 解析只读网络/频段/速率三项，不需要的字段跳过，无数组越界（字段按 `,` 切分且每个比较前判长度）。

**json_util**
- `json_object_root` 三重校验（长度 <1024、深度 ≤8、必须 object、`require_null_terminated=1`）正确。
- `json_number_to_str` 用 `tmp[40]/dig[20]/fd[6]` 自实现定点化，**完全规避 nano 无 `%f`**；`n+1 > cap` 先判后写，无溢出。
- `json_scalar_ok` / `json_dl_legal` 对下行值做白名单校验，`tmp[24]` 与 `json_item_text` 上限一致。
- `json_serialize` 失败时 `buf[0]='\0'`，不写半截字符串。
- 数组下标全部由 `id` 白名单（led/com0/motor）驱动，**不由外部长度直接索引**；`json_uint_to_str` 有范围检查。
- `%.1f` 类浮点格式化：全工程无实际调用（仅注释），不构成 P0。

**Key**
- `Key_Tick` 1ms 周期、消抖阈值合理；`Key_Check` 无越界保护且无调用点（L3A-12）。

---

### 附：本次审计产出的临时文件（在 `tools/audit/out/` 下，可删）
`_lora_paths.txt`、`_lora_sel.txt`、`_ref_gw_lora.txt`、`_ref_node_lora.txt`（LoRa 例程定位与转码中间产物）。
未修改任何源码，未运行整机构建。
