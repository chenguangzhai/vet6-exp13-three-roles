# S4 状态机穷举（VET6_Project）

以源码为准重建“状态 × 事件 → 下一状态/动作”；s2 各层报告只做交叉核对（已修项按当前代码判定）。
所有结论带 `file:line`；“需上板”= 仅凭代码无法判定。行号基准：2026-12-13 工作区。

**覆盖 9 台 / 50 态**：RadioLink 3、ESP-12 13、BLE 3+4、ZigBee 8、EC600M 7+4、BC260Y 4+4（含 13 步链）、Servo 3、Sensor 3、Modbus 2。
**统计**：不可达状态 1；无法退出的等待 5；事件清后再等 6；重入/并发 3。
## 1. RadioLink（BSP/RadioLink/radiolink.c）

| 状态 | 事件 | 动作 → 下一状态 |
|---|---|---|
| phase0 空闲 | Select(m)，owner[slot]==m | 直接 true（不复位、不重连）(266-269) |
| phase0 | Select(m)，phase!=0 | false，不排队 (270-273) |
| phase0 | Select(m) 正常 | owner=NONE、boot=NONE、pending=m、FlushRx、选通、RST↑ → phase1 (276-286) |
| phase1 | t≥rst_ms | RST↓、t_sw 复位 → phase2 (321-326) |
| phase2 | t≥RL_SETTLE_MS(=50ms, .h:74) | FlushRx、owner=pending、drv->init() → phase0 (337-347) |
| phase0 | 存在 s_boot[i] | 取一路补切，失败回填下轮 (294-311) |
| 每轮 | — | 对每个 owner 调 drv->task() (350-358) |

**结论**：①不可达：无（phase2 的 d==NULL 为防御分支 331-336）。②死等：无，两相均定时。③事件清后再等：Select 先清 owner/boot 再异步 init，期间 Active()=false，上层只能靠 Active 判断，数据静默丢；Select 返回“已受理”而非“已就绪”(286)，CLI 打 true 后立刻 send 必失败（cli.c:1302）。④重入：只在主循环调用，无 ISR 重入（main.c:374-451）。
## 2. ESP-12（Middle/Radio/WiFi/esp12.c）

| 状态 | 事件 | 动作 → 下一状态 |
|---|---|---|
| IDLE→SETTLE | SETTLE 800ms 到点 | → AT_PROBE（见 1160-1331） |
| AT_PROBE | “OK” / 1s×5 失败 | 成功→SET_MODE；5 次失败→rewind(SETTLE) (271-281) |
| SET_MODE | OK / ERROR / 1.5s×2 | 成功→JOIN；用尽→rewind(SETTLE) |
| JOIN/MUX | WIFI CONNECTED/GOT IP / JOIN 15s×3 / ev_closed | 成功→MUX→OPEN_LINK；用尽→FAIL；ev_closed→rewind(JOIN) |
| OPEN_LINK | OK / ev_conn / err / 8s×2 | 成功且 AP→WAIT_PEER；STA→TO_TP；用尽→rewind(OPEN_LINK) |
| WAIT_PEER | ev_conn‖peer(1263) | 清 ev_conn → READY；**无超时、不看 ev_closed** (1259-1274) |
| TO_TP | CIPMODE=1→CIPSEND→‘>’ | 每子步 1.5s/3s×2，失败 rewind(OPEN_LINK)；成功→READY (1063-1108) |
| READY | ev_closed(1285-1288) | 清 ev_closed → AP:WAIT_PEER / STA:rewind(OPEN_LINK) |
| READY | STA 且 want_exit | → EXIT_TP (1297-1300) |
| EXIT_TP | q_cnt==0 && 静默 1s → “+++” | → sub1 → AT_OPEN；失败 rewind(OPEN_LINK) (1115-1153) |
| AT_OPEN | ev_closed / want_enter | rewind(OPEN_LINK) / TO_TP (1305-1317) |
| FAIL | 5s | cycle=0 → SETTLE |
| 发送子机 | prompt / SEND OK / 超时 | sub0 1s 超时 abort(964)；sub2 5s 超时 abort(998) |

**结论**：①不可达：无。②死等：AP 无客户端时 WAIT_PEER 永久且无失败上报（1259-1274，设计性，需上板确认是否部署 AP）；EXIT_TP 依赖 q_cnt==0，但每帧发送有 1s/5s 超时(964/998)，可退出。③事件清后再等：`esp12_send_cmd` 清事件(308)而应答可能迟到，`esp12_wait` 只清 ev_err(324-366)→迟到 CONNECT/OK 被下一条命令当成本次成功；`ev_closed` 在 enter 时不清(203-264)，WAIT_PEER 期间收到的 CLOSED 会残留到 READY 把刚建立的会话踢掉（557/582/725 + 1285-1288），客户端须再断一次才恢复。④并发：tx_busy 时整机返回(1164-1167)，无跨态发送。
## 3. BLE（Middle/Radio/BLE/ble.c）

| 状态 | 事件 | 动作 → 下一状态 |
|---|---|---|
| IDLE | — | **全文件无赋值点**（枚举 ble.c:35-41） |
| BOOT | 3s | 发唤醒串 → WAKE_WAIT (212-235) |
| WAKE_WAIT | 1s | drop_rx → READY (236-244) |
| READY | — | 空动作，无探活/无断链检测 (245-268) |
| AT_IDLE | Ble_AtCmd | ENTER→500ms 发 cmd→WAIT (138-173) |
| AT_WAIT→AT_EXIT | 含 “OK” 或 400ms；300ms | 发 “AT+EXIT”→IDLE+FlushRx |

**结论**：①不可达：**BLE_ST_IDLE**（无任何赋值/使用）。②死等：WAIT/EXIT 均定时；但 READY 永不离开，模块重启/断链后 `Ble_Ready()` 恒真(270-273)、Send 仍返 true(291-299)→上层持续误判、数据静默丢。③事件清后再等：Ble_AtCmd 不清 RX FIFO(321-348)，上次透传残留的 “OK” 会让 strstr 立刻命中→AT 假成功。④并发：at_collect 收字节即 Timer_Reset(109-133)，AT 期间到达的透传数据被当命令回显。
## 4. ZigBee（Middle/Radio/ZigBee/zigbee.c）

| 状态 | 事件 | 动作 → 下一状态 |
|---|---|---|
| SETTLE | 100ms | → STATUS (ZG_SETTLE_MS:37) |
| STATUS | +0x00 状态帧 | 解析 net_status → after_status(628-643)：JOINED→READY；join_opened/JOINING→WAITJOIN；否则 DEVTYPE |
| DEVTYPE→PANID→OPENJOIN | 配置应答 OK / 3 次重发失败 | 逐级推进；OPENJOIN 置 join_opened=1→WAITJOIN；失败 fail(615-621) |
| WAITJOIN | 每 10s 读状态；每 60s 补开窗口一次 | 未入网→保持；入网→READY；**无失败出口** (752-786) |
| READY | net_status!=JOINED / 每 30s 健康读 | → WAITJOIN / 保持 (788-806) |
| READY | 0x82 上报 | dst=0xFFFF 时 dst=p[4]<<8|p[3] 永久改单播，回调 (418-441) |
| 任意 | 0x80 节点事件 | 仅计数，不用 (448-479) |
| txq | 仅 READY 时发 | 20ms 间隔；出 READY 不清队列 (858-883) |

**结论**：①不可达：无。②死等：WAITJOIN 无放弃、无模块硬复位（752-786），协调器离线时永久等待（只有 60s 补开窗口）。③事件清后再等：cmd_poll 300ms 重发、3 次失败才置 fail(522-542)；READY 出网后 txq 积压不清，重连即补发陈旧命令(858-883)。④并发：单线程；Init 的 memset 会清 RxHandler(892-906)，先 Set 后 Init 会丢回调。
## 5. EC600M（Middle/Cell/ec600m.c，4G）

| 状态 | 事件 | 动作 → 下一状态 |
|---|---|---|
| AT | OK / 每 1.5s 重发 AT / 5s | → NET+发 CGATT=1；超时→ERROR (1011-1030) |
| NET | +CGATT:1（仅 st==NET）/ 20s 未附着 | → OPEN+发 AT+QMTOPEN (687-696)；超时→ERROR (1032-1056) |
| OPEN | +QMTOPEN:0,0 / 重试<2 / 15s | → CONN+发 QMTCONN (706-748) |
| CONN | +QMTCONN:0,0,0 / 15s | → SUB+发 QMTSUB (751-780) |
| SUB | +QMTSUB:…,0（n≥3）/ 10s | → READY (783-803) |
| READY | — | **空实现，无保活** (1135-1137) |
| 任意 | +QMTSTAT≠0 | goto_error(675-684)：补 0x1A、排 QMTCLOSE、ERROR (262-325) |
| ERROR | 5s | → AT（不硬复位） |
| PUB:IDLE | READY 且有队列 | → WAIT_PROMPT+发 QMTPUB (848-871) |
| PUB:WAIT_PROMPT | ‘>’ / 1s | → SENDING；超时 ack 失败 |
| PUB:SENDING | 分片 16B，全发完 | → WAIT_RESULT（无超时，靠 tx 排空） |
| PUB:WAIT_RESULT | +QMTPUB:0,0,0 / 5s / ERROR | 出队；连败 3 次→goto_error (911-1008) |

**结论**：①不可达：无。②死等：READY 无保活，模块假死只能等发布 3 连败；ERROR 循环不 Board_ModuleReset（只有 Init 有 1155-1177），永久“重握手”。③事件清后再等：QMTSUB 段数不足按成功(790-801)→假 READY；`+QMTOPEN` 只认 open_step==2(728)，超时重发后迟到的应答被丢→再等 15s。④并发：publish 单飞、tx_service 每轮 16B，无重入。
## 6. BC260Y（Middle/Radio/NB/bc260y.c）13 步链

| 状态 | 事件 | 动作 → 下一状态 |
|---|---|---|
| IDLE | 500ms | → RUN，step=ATE0 (1623-1655) |
| RUN | 每步：发送→应答/超时/重试 3 次 | 成功→next；超时→retry；用尽→ERROR (1562-1618) |
| RUN:CEREG/CGATT | 每 1s 轮询；20s 预算 | **t_step 预算不被轮询刷新**（1571-1582 已修，先存 t_budget 再复原） |
| RUN:QIACT | got_ok‖got_err | 标记完成 (1374-1415)；CGPADDR 超时直接 next(1601-1610) |
| RUN:MTOPEN/MTCONN | 仅 RUN 且步匹配 | 按 +QMTOPEN/+QMTCONN 字段判成败 (1030-1076) |
| RUN | +QMTSTAT≠0 | **被忽略**（只认 READY，935-943）→ 靠步骤超时兜底 |
| MTSUB 完成 | — | → READY (1540-1557) |
| READY | — | 空实现；+QMTSTAT≠0→ERROR (1639-1643/935-943) |
| READY | 发布连败 3 次 | → ERROR (1240-1334) |
| ERROR | 5s | → RUN，step=ATE0（不硬复位）(1623-1655) |
| PUB 子态 | 同 EC600M 四态 | IDLE/WAIT_PROMPT/SENDING/WAIT_RESULT，1s/5s/失败 3 次 (1240-1334) |

**结论**：①不可达：无。②死等：每步 3×预算后进 ERROR，永不硬复位（仅 Init 1658-1677 有 Board_ModuleReset）；READY 无保活。③事件清后再等：`nb_step_send` 发指令时 clear_flags(1438-1516)，上一步迟到的 OK 可满足 ATE0/AT/CGMR/QICSGP→提前推进；轮询分支 clear_flags 会清掉同一轮刚到的 +CEREG(1571-1582)，只是延后一次轮询。④并发：pump→pub→tx→state 固定顺序(1179-1185)。

## 7. 伺服电机（BSP/Motor/servo_motor.c）

| 状态 | 事件 | 动作 → 下一状态 |
|---|---|---|
| IDLE | 有 active 且总线空闲 | 组帧发送→ACK_WAIT（deadline=ACK+T35+20）(690-736) |
| IDLE | 发送失败 | FAULT + drop → IDLE (713-731) |
| ACK_WAIT | 0xFB OK | ack++、ApplyActive、drop → IDLE (742-750) |
| ACK_WAIT | 帧错（头/和校验） | ScheduleRetry：retry<2→RETRY_WAIT 保留原帧；否则 FAULT+drop (568-588, 767-772) |
| ACK_WAIT | 状态码错 | 按“已下发”收尾，err++ (775-780) |
| ACK_WAIT | **超时** | **按“已下发”收尾，不重发、不置 FAULT** (781-791) |
| RETRY_WAIT | 50ms | 原帧重发→ACK_WAIT (803-827) |
| 任意 | 急停 s_estop | tx_state!=IDLE→AbortActive；抢总线发 0xF7，不等应答→FAULT (644-685) |

**结论**：①不可达：无。②死等：无，均有 deadline。③事件清后再等：帧错重发原帧对 MOVE_REL 是**重复执行**（相对位移翻倍，767-772/826）；超时被当成功→电机没动仍上报成功、FAULT 在超时路径不可达（与 servo_motor.h:23/25 契约矛盾，s2-l2a A-01 仍在）。④并发：急停只在 tx_state!=IDLE 时作废在途命令，Stop 已清 active_valid(869) 故无“急停后又执行旧命令”；FAULT 不锁存(584-586)，下一条成功即清除。
## 8. 继电器写队列（BSP/Sensor/sensor.c）

| 状态 | 事件 | 动作 → 下一状态 |
|---|---|---|
| WR_IDLE | Sensor_RelayWrite/Mask | 置 s_wr_busy、Modbus_WriteRegs 入队 (512-544) |
| WR_BUSY | 回调成功 | 更新 s_relay_do/valid、busy=false (449-467) |
| WR_BUSY | 回调失败 | 只 busy=false，缓存不动、不重试 (466) |
| WR_BUSY | 5s 超时 | 强制 busy=false（事务仍在途）(691-695) |
| MASK | 逐位提交，busy 时停 | 4 通道串行；单路写会静默丢弃剩余位 (551-574, 768) |

**结论**：①不可达：无。②死等：5s 兜底，无永久卡死。③事件清后再等/错配：超时清 busy 后旧事务仍会回调，而回调用**全局** s_wr_com/s_wr_on(453-466) 而非提交快照(530-532)→结果可能记到已推进的下一通道；Mask 恒返 true(789-790)、失败静默（s2-l2a A-04 仍在）。④并发：回调在 Modbus_Poll 栈内执行(modbus_rtu.c:350-355)，回调不重入 Modbus，安全。
## 9. Modbus 主站（Middle/Modbus/modbus_rtu.c）

| 状态 | 事件 | 动作 → 下一状态 |
|---|---|---|
| IDLE | 写队列非空 | pop→Acquire；失败回滚队首(418-423)；Send 失败 Release→IDLE |
| IDLE | 读设备到点 | Acquire/Send；失败下一轮(380-402) |
| WAIT | TakeResponse>0 / 超时 / BUSY | 解析→mb_finish；失败也推后一个周期 (436-480, 345-378) |
| WAIT | 无应答 | rs485_bus.c:246 300ms 超时→RX_TIMEOUT |

**结论**：①不可达：无。②死等：无（300ms 兜底）；但部分帧永远凑不齐时靠 T3.5 静默判帧返回残帧→CRC 失败，不卡死。③事件清后再等：Acquire 要求总线上无残留帧（rs485_bus.c:133-143），空闲期野帧由 Poll 排空(106-113)，不会“清完再等”卡住。④并发：单事务，Acquire/Release 严格配对（发送失败路径已 Release 398/427）。
## 跨层组合风险

1. **切回 4G/LoRa 不复位驱动状态机**：`cell_init_adp`/`lora_init_adp` 是空函数(radiolink.c:82-88、33-37)，但 Select 已硬件复位目标模块(284)→phase2 认为“已 init”，驱动内部状态与模块实际脱节；上层 `Active()` 立刻为真，首帧必落空（需上板看模块启动时间 vs RL_SETTLE_MS=50ms）。
2. **Role 初始化与 RadioLink 归属无关**：网关 `Role_Init` 无条件 `Cell_Init()`(role.c:639)，节点无条件 `LoRa_Init()`(role.c:142)；若槽位配置为 NB/ZigBee，非 owner 驱动也被初始化/复位，且其状态机随后不再被调度（Cell_Task 受 Active 门控 role.c:656-659）→ 切回时从陈旧状态继续（与第 1 条叠加）。
3. **数据出口未接线**：全工程只有 `LoRa_SetRxHandler` 有调用者；`RadioLink_SetRxHandler`(radiolink.c:411-427)、Zigbee/Esp12/Ble/Nb 的 SetRxHandler 零调用→0x82 上报、WiFi/BLE/NB 下行在入口即被 `if(cb)` 丢弃（zigbee.c:991、esp12.c:1451、ble.c:301、bc260y.c:1765）。
4. **切换期无断链事件**：Select 立即把 owner 置 NONE(276)，Role_Task 直接跳过对应 Task，驱动内待发队列/半帧无人收尾，上层无“链路断开”通知，只能看 Active()。
5. **急停无总线优先级**：servo 急停要 Acquire(644-685)，拿不到就下一轮再试；Modbus 单事务最长 300ms + 电机自身 50ms 间隔，急停最坏被推迟数百 ms（无上限抢占）。
6. **Sensor 5s 写超时 vs Modbus 300ms 事务**：超时阈值远大于一次事务，正常不会触发；一旦触发即进入“在途事务 + 新通道”并存，配合第 8 节的全局变量回调→缓存错位（需上板造总线故障复现）。
7. **ZigBee 多节点 dst 学习**：0x82 广播后永久改单播(429-432)，多节点/多网关部署时只保留最后上报者；当前工程按单网关设计，需上板确认拓扑。
## 需上板（代码无法判定）
- ESP-12 AP 模式是否启用（`ESP12_MODE_AP`）→ 决定 WAIT_PEER 死等与 ev_closed 残留是否可达。
- 4G/NB 是否共用电源/复位，NB 占用 UART4 期间 EC600M 是否掉线 → 决定跨层第 1、2 条的实际后果。
- 伺服固件对 `MOVE_REL` 重发的语义（绝对/相对）→ 帧错重发是否真的造成位移翻倍。
- Uart_Write 在环形缓冲满时的行为（阻塞/丢字节）→ 影响所有驱动的 SENDING 子态与主循环节拍。
