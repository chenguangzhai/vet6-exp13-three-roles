# L3c 蜂窝（NB / 4G / MQTT 封装）审计结论

审计范围（逐文件全文读）：`Application/Middle/Radio/NB/bc260y.c`(2142 行)/`.h`、
`Application/Middle/Cell/ec600m.c`(1525 行)/`.h`、`Application/Middle/ML307/ml307.c`/`.h`、
`Application/Middle/Cell/cell.c`(174 行)/`.h`。
为核对调用契约与时间预算，另读了连接/驱动层：`Application/BSP/RadioLink/radiolink.c`(589 行)、
`Application/BSP/UART/uart_app.c`(551 行)、`Application/BSP/Board/board_module.c`(106 行)、
`Application/App/Role/role.c`(680 行)、`Application/App/Cli/cli.c`（相关命令段）、`Application/Middle/Cell/cell.h`。

参照：`参考/旧/STM32基础实验例程/.../实验21-2-4G模块EC20（`ec20_21.c`, 688 行，全文读）`、
`实验18-2-BC26（`bc26.c`, 469 行，全文读）`、`参考/旧/比赛设备相关资料/比赛设备相关资料/4G模块EC20AT指令/Quectel_EC200x&EC600S&EG912Y系列_MQTT_应用指导_V1.0.pdf`（33 页）。
**手册 PDF 文本层是 GBK 乱码，只有 ASCII 参数名可读**，下文的参数名引用只取可读部分，语义未核清的一律进第五节。

---

## 一、问题清单（按级别排序）

| 编号 | 级别 | 位置(file:func:line) | 现象 | 后果 | 证据/复现 | 建议修法 |
|---|---|---|---|---|---|---|
| N1 | **P1** | bc260y.c:nb_run:1564-1570 → nb_step_send:1508-1510 → nb_run:1595 | 轮询型步骤（CEREG/CGATT）每 1s 重发查询时，`nb_step_send()` 把 `t_step` 重置成「现在」，第 1595 行的超时判断 `now - t_step >= 20000` 永远不成立 → 这两步的 `nb_step_timeout()`/`nb_step_retry()` 是死代码 | 无网/无卡/未注册（模块对 `AT+CEREG?` 正常回 `+CEREG: 0,2` + `OK`，不返回 ERROR）时，状态机**永久停在 `cereg` 步**：既不前进到 READY，也不触发 3 次重试进 ERROR 重连。`Nb_Ready()` 恒 false，NB 永不自动恢复 | 1564-1570 置 `sent=false`；控制流落到 1572 `if (!s_nb.sent)` → 1578 `nb_step_send()` → 1509 `s_nb.t_step = Board_Millis();`。注释 1563 写「但不重置本步超时预算」，与代码相反（正是「别把注释当结论」） | 轮询分支不要走 `nb_step_send()`：直接 `nb_tx_push("AT+CEREG?\r\n")` 或给 `nb_step_send` 加「本步已发过则只重发、不刷新 t_step」参数；或把轮询计时与 `t_step` 分成两个变量 |
| N2 | **P1** | ec600m.c:ec600m_test_build:1311-1312 vs ec600m.c:ec600m_build_sub:374 | 自检断言 `strstr(cmd, "\",1\r\n")`（QoS=1），而实际组包是 `AT+QMTSUB=0,1,"%s",0\r\n`（QoS=0） | `Ec600m_SelfTest()` 恒返回 1 → `Cell_SelfTest()`（cell.c:123）→ `role selftest` / `cell selftest`（cli.c:518-520）永远报 FAIL，自检失去门禁作用；真出问题时没人能靠它区分「原本就红」还是「新坏」 | 1307 行断言 `EC_PREFIX_IS(cmd, "AT+QMTSUB=0,1,\"")` 之后，1311-1312 两处 `strstr(...) == NULL` 判断里第二处要 `"\",1\r\n"`；组包 374 行 `snprintf(... "AT+QMTSUB=0,1,\"%s\",0\r\n" ...)` | 把断言改成 `"\",0\r\n"`；或把组包改成 QoS=1（须先按第五节确认平台是否接受 QoS1） |
| N3 | **P1** | cell.c:Cell_Publish:70-76 | `CELL_BACKEND_ML307` 分支 `(void)json; return Ml307_PublishDemo();` —— 忽略调用方 JSON，发的是 ml307.c 内写死的演示 JSON | 切回**唯一实机验收过的 ML307 后端**时，role.c:505 精心拼的 `[{"id":"com0","value":"1"}]` 不发，平台收到的是假数据 → **数据错**（严重度等同 P0，仅因当前宏指向 EC600M 才未暴露） | 代码自带注释「缺口（已在交割回报里写明）：ml307.h 只有 Ml307_PublishDemo()… 等 ml307.c 重写补出 Ml307_Publish(const char *)」 | 给 ml307.c 补 `Ml307_Publish(const char *json)`（把 `ml307_start_publish()` 的固定串换成入参），cell.c:75 改为转调；补齐前 `Cell_Publish` 应返回 false 而不是假装成功 |
| N4 | **P1** | cell.c:Cell_SetDownlink:79-91 | ML307 后端只把回调存进 `s_ml_cb` 并打印「暂无下行注册口，回调先缓存不生效」，从不调用；ml307.c 也没有 `+MQTTRECV/URC` 下行解析 | ML307 后端下 role.c:620 注册的 `Role_OnMqttDownlink` 永不触发 → 平台下行的角色控制指令全丢（`cell.h` 契约有 `Cell_SetDownlink`，ML307 侧契约落空） | cell.c:84-89 原样代码；ml307.c 全文无下行 payload 解析路径 | 与 N3 一起补 ml307 的 `Ml307_SetDownlink()` + `+MQTTRECV` 解析 |
| N5 | **P1** | radiolink.c:cell_init_adp:82-88 + s_drv_cell:118-127 + RadioLink_Task:333-336 | `s_drv_cell.init = cell_init_adp` 是**空函数**（注释称「4G 初始化在 Role_Init」），而 `RadioLink_Task` 在切到某模块时只调 `drv->init()` | 运行期执行 `link select 4g`（cli.c:119）→ 只做 50ms 复位脉冲（radiolink.c:333 前）+ 空 init → 模块被硬复位，但 `s_ec.st` 仍停在 `CELL_ST_READY`，`Cell_Ready()` 恒真；发布全部黑洞，约 3 包后才靠 `pub_fail_streak` 自愈（ec600m.c:1001） | 对比 NB 侧：`RlDrv_Nb.init = Nb_Init`（bc260y.c:1646）会 `memset(&s_nb,0,…)` 重跑全链，4G 侧不会；ec600m.c:1135-1137 READY 态空实现，不做存活检查 | `cell_init_adp()` 里调 `Ec600m_Init()`（它本身已含 50ms 复位 + FlushRx，与 link 的脉冲不冲突），或 ML307 后端调 `Ml307_Init()` |
| N6 | **P1** | bc260y.c:nb_dispatch_line:1053-1073 | `+QMTCONN` 只在 `n >= 3` 且 `v[1]==0 && v[2]==0` 时置 `f_mtconn`；手册写的格式是 `+QMTCONN: <client_idx>,<result>[,<ret_code>]`，`ret_code` 是**可选** | 若实测固件只回 `+QMTCONN: 0,0`（2 段），`nb_step_done()`（1403-1404）永假 → 该步等 15s 超时 → 重试 3 次 → ERROR → 5s 重来，**永远连不上**（MTCONN 非轮询步，超时本身是有效的） | 1062 行 `if ((v[1] == 0) && (v[2] == 0))`；手册 PDF 第 24 页 URC 表 `+QMTCONN: <client_idx>,<result>[,<ret_code>]` | `n>=2 && v[1]==0` 即视为成功，`n>=3` 时再校验 `v[2]` |
| N7 | **P1**（跨层，根因 BSP） | uart_app.c:Uart_Write:351-371 + bc260y.c:46 / ec600m.c:69 日志宏 + ml307.c:113 | `Uart_Write` 是 `HAL_UART_Transmit(...,UART_TX_TIMEOUT=1000)` 阻塞整包；`NB_LOG/EC_LOG` 直接 `Uart_Printf`，`vsnprintf` 100B 缓冲后一次性阻塞发送 | 单次 `Nb_Task`/`Ec600m_Task` 最坏阻塞 8.7ms（100B@115200）、下行 URC 日志 5.6ms（bc260y.c:926 截 64B 正是为此）、ML307 整行 194B ≈ 17ms —— 违反简报硬约束「Task 单次 < 2ms」（远小于 1s，功能不致命） | uart_app.c:370；bc260y.c:926 注释自承「整条 256B 打到 115200 要 20 多毫秒」；ml307.c:113 `Uart_Write(ML307_UART_CH, buf, n)` 整行 | 层内可做：日志改成「攒一行、下轮发」或加 `NB_LOG_EN` 分级开关（ml307.c 已有 `ML307_LOG_EN` 范式）；根治在 BSP 改 RingBuffer+中断发送 |
| N8 | **P2** | bc260y.c:nb_parse_cgpaddr:626-659 + nb_run:1597-1600 | 只认 `+CGPADDR: 1,"1.2.3.4"` 带引号形式，无引号返回 -3 | 官方 BC26 例程的实测应答是**不带引号**的（`实验18-2 bc26.c` 取 `+CGPADDR: 1,21.176.194.17,...`）→ 若 BC260Y 同款，IP 恒为空串，`s_nb.ip` 只影响日志与自检 JSON；该步靠 3s 超时被跳过（1597-1600），不阻断连网 | 640-657 用 `strchr(p,'"')`，找不到即 -3；1597-1600 对 CGPADDR 超时走 `nb_step_next()` | 两形式都收：先找引号，找不到就按逗号后到行尾扫点分十进制 |
| N9 | **P2** | bc260y.c:nb_build_sub:341 vs 实验21-2 ec20_21.c:452 | BC260Y 用 `AT+QMTSUB=0,1,"topic",1`（QoS=1），官方 EC20 例程用 `…,0`（QoS=0） | 差异：QoS1 需要模块侧 PUBACK 往返并占更多缓冲；若平台/模组对下行 QoS1 支持不好，订阅可能被拒（回 `+QMTSUB: 0,1,<非0>`）→ 由 1086-1094 判错 → ERROR | 341 行组包；例程 452 行 `AT+QMTSUB=0,1,"test1",0`；任务书口径说 QoS1（340 行注释） | 保持现状但列入第五节上板确认；建议默认 QoS0（与例程一致、与 ec600m 一致） |
| N10 | **P2** | ec600m.c:ec600m_state_at/net:1011-1056 | EC600M 链路**没有** `AT+CPIN?`、`AT+CSQ`、`AT+CREG?` 任何一步，直接 `AT` → `AT+CGATT=1` → 轮询 `AT+CGATT?`/`AT+QNWINFO` | 无卡时报错点被推到 30s 注网超时（`EC600M_NET_TIMEOUT_MS`）才暴露，现场排查要靠猜；也没有信号强度可上报（`Cell_Stats` 只有 ok/err 计数） | 1017/1050/1054 三条命令；官方例程 ec20_21.c:91(CPIN?)/149(CSQ)/181(CREG?) 都有 | 加 `AT+CPIN?`（12s 超时内可失败即 ERROR 早报）与 `AT+CSQ`（顺带填 `Ec600m_Info`） |
| N11 | **P2** | ec600m.c:Ec600m_Init:1169-1171 | 注释说「官方是 PE11 高 50ms→低 50ms 再等 5s 冷启动」，实现只有 `Board_ModuleReset()` 一次 50ms 脉宽 | 若模块要求「先拉高再拉低」或脉宽不够，冷启动可能不生效（复位不彻底，靠后续 AT 探活兜底 → 只是慢 12s） | 1171 `Board_ModuleReset(BOARD_MODULE_4G);`；board_module.c:66-91 `pulse_reset` 只做 `SET→Delay→RESET` | 与例程对齐：`SET 50ms → RESET 50ms`，或直接把注释改成实况（避免后人被骗） |
| N12 | **P2** | cell.c:Cell_SelfTest:119-124 | 无论后端选谁，都调 `Ec600m_SelfTest()` | ML307 后端下自检验的是「当前不用的那套 AT 逻辑」，通过/失败都不代表实际链路；注释 121-122 说「两侧都跑同一套」实为只跑 EC600M 的 | 123 行 `return Ec600m_SelfTest();`（无 `#if`） | `#if CELL_BACKEND_EC600M` 分支里各自 `SelfTest`，公共纯逻辑抽到无后端无关的自检文件 |
| N13 | **P2** | ml307.c:ML307_ST_READY:814 + ml307.c:Ml307_PublishDemo:895 + cell.c:75 | ML307 内部 READY 态自带 `Timer_Expired(&t_report, ML307_REPORT_MS)` 周期上报，同时 `Ml307_PublishDemo()` 也能触发；role.c:483 每 1s 又调一次 `Cell_Publish` | ML307 后端下上行是「内部周期 + 角色 1s 触发」双源，条数与内容都不可预期（叠加 N3 的固定 JSON，平台看到的更像噪声） | 814 行 `Timer_Expired(&s_ml307.t_report, ML307_REPORT_MS)`；895-900 `Ml307_PublishDemo` 直接 `ml307_start_publish()` | 去掉内部自驱上报（`t_report` 那份），改成只由 `Cell_Publish` 驱动 |
| N14 | **P2** | ml307.c:702 日志文案 | 打印 `[ML307] 初始化：USART1(PA9/PA10) 115200`，实际通道是 `CELL_UART_CH = UART_4G`（uart_app.h 映射到 UART4 / PC10-PC11） | 现场按日志去查 PA9/PA10 会找错脚（纯文案错，无功能影响） | cell.h:33 `#define CELL_UART_CH UART_4G`；uart_app.h:10-13 | 文案改成 `UART4(PC10/PC11)` |
| N15 | **P2** | bc260y.c:NB_PUB_END_MODE:31 / nb_end_at:1158-1172 | `NB_PUB_END_MODE==1` 分支是「payload 发完不补结束符，直接等 `+QMTPUB: 0,0,0`」 | Quectel 的 `AT+QMTPUB`（非 PUBEX）在无长度参数时必须用 0x1A 收尾（例程 ec20_21.c:486-507 就是发完 `test!` 再发 `0x1A`），所以该分支对 Quectel 系模块**必然不结束**；目前默认 0 正确，但注释把 1 描述成「部分固件口径」有误导性 | 26 行 `#define NB_PUB_END 0x1AU`；31 行 `#define NB_PUB_END_MODE 0`；1163-1171 分支二 `return 0U` | 删掉分支二，或改成「用 `AT+QMTPUBEX`（带 length）时」才走该分支 |

**级别计数：P0 = 0；P1 = 7（N1–N7）；P2 = 8（N8–N15）。**

> P0 为 0 的说明：本层没有「上板必现」的错帧/越界/初始化顺序错；N3/N4 的数据错只在切 ML307 后端时必现，按「特定条件」归 P1，严重度按数据错看待。N1 在无网现场会造成卡死，是本次最该先修的一条。

---

## 二、一致性对照（与官方例程）

| 模块 | 档(一致/等价/差异) | 例程依据(file:line) | 说明 |
|---|---|---|---|
| ec600m.c 整体结构（四段 Task、`pub` 子状态机 IDLE→WAIT_PROMPT→SENDING→WAIT_RESULT、16B 分片） | 一致 | `ml307.c`（同目录已实机验收版）：同样四段 + 子状态机 | 三者（ml307/ec600m/bc260y）结构同源，ec600m 明显是照 ml307 的骨架写的，只是把 `MIPCALL/MQTT` 系列换成 `QMT` 系列 |
| `AT+QMTOPEN=<idx>,"host",1883`（端口**不带**引号） | **一致** | 实验21-2 `ec20_21.c:384` | 例程原样：`AT+QMTOPEN=0,"QMT_EC20_HOST",1883`；ec600m.c:337、bc260y.c:294 均按此写 |
| `AT+QMTCONN=<idx>,"clientid","user","pass"` | **一致** | `ec20_21.c:421` | 三角色顺序与例程相同；bc260y.c:317 把它标成「待实物核对」，其实例程已证 |
| `AT+QMTPUB=<idx>,0,0,0,"topic"` → 等 `>` → payload → `0x1A` → 等 `+QMTPUB: 0,0,0` | **一致** | `ec20_21.c:486-507`（发 `test!` 后 `EC20_USART_TxChar(0x1A)`） | ec600m.c:391 组包 + 887 `tx[0]=(char)EC600M_PUB_END`；bc260y.c:363 + 1165 同口径 |
| `AT+QMTCFG="recv/mode",0,0,1` | **一致** | `ec20_21.c:355` | 参数名经手册证实为 `<msg_recv_mode>,<msg_len_enable>`（PDF 第 9/15 页），`0,0,1` = 消息以 URC 上报且 URC **带长度字段** |
| `+QMTRECV` 解析格式 `+QMTRECV: <client_idx>,<msgid>,<topic>[,<payload_length>],<payload>` | **一致** | 手册 PDF 第 23 页（`AT+QMTRECV` 说明）、第 24 页（URC 表） | ec600m.c:504-569 按「5 段带主题」解析，与手册一致；bc260y.c 同时兼容有/无主题两种（916-931 → nb_parse_qmtrecv） |
| `+QMTSUB: <client_idx>,<msgid>,<result>[,<value>]` → 结果码在第 3 段 | **一致** | 手册 PDF 第 7/19 页 URC 表 | ec600m 取 `v[2]`；bc260y 取 `v[2]`（1086）且 `n<3` 时按成功（1096-1098，属**差异-宽容**，见下） |
| `+QMTSTAT: <client_idx>,<err_code>` | **一致** | 手册 PDF 第 24 页 4.1 节 | 两个驱动都在 `+QMTSTAT` 且 err_code≠0 时重连（bc260y.c:935-944 / ec600m.c dispatch） |
| `+QMTSUB` QoS：ec600m=0 / bc260y=1 | **差异** | `ec20_21.c:452`（QoS=0） | ec600m 一致；bc260y 取 QoS1（任务书口径），例程无此写法 → 见 N9 与第五节 |
| `AT+QIACT` | **差异（例程无此步）** | `ec20_21.c` 全文无 `QIACT`/`QICSGP`（EC20 自动 PDP） | ec600m 也不发 QIACT（与例程一致）；bc260y 发 `AT+QICSGP`+`AT+QIACT=1`，属 NB 必需而非抄错，但**无例程依据** → 第五节 |
| `ATE0` 关回显 | **差异（例程不用）** | `ec20_21.c` 未发 ATE0 | bc260y 第 1 步就 `ATE0`（1444）；ec600m 不发。两者都能工作（bc260y 的回显行会被 dispatch 当未知行丢弃），只是风格不统一 |
| `AT+CGATT=1` 后立刻 `AT+CGATT?` 轮询 | **等价** | `ec20_21.c:233/259`（例程是 CGATT=1 → CGATT? 各一次，无轮询） | ec600m.c:1017→1054 改为 1s 周期轮询（≤30s），比例程更耐慢注网；等价性：例程 3s 超时就判失败，本实现允许 30s，属**放宽**，不改变成功判定条件（都要 `+CGATT: 1`） |
| 复位时序（PE11 50ms + 5s 冷启动） | **等价（偏弱）** | `ec20_21.c` 注释段（高 50ms→低 50ms→等 5s） | 实现只做一次 50ms 脉宽（N11），但 `CELL_ST_IDLE` 确实等满 `EC600M_BOOT_MS=5000`（ec600m.c:1063），总时延一致 |
| `+QMTOPEN` 成功后 16s 内不 `QMTCONN` 会被 `+QMTSTAT: 0,1` 踢掉 | **一致（已规避）** | `ec20_21.c:387-393` 注释 | ec600m.c:706-748 在 `+QMTOPEN` 分支里**立即** `enter(CONN)` 并 `send(QMTCONN)`，未等下一轮 Task → 合规 |
| bc260y.c 的 13 步 QMT 链 | **例程不可比** | 实验18-2 `bc26.c` 是**电信 IoT 平台 LwM2M**（`AT+QLWSERV` 205/209、`AT+QLWOPEN` 330、`AT+QLWDATASEND` 399），全程无 MQTT | 结论：BC260Y 链**没有任何例程可对照**，全部进第五节。唯一可借：该例程在不发 QIACT 的情况下直接 `AT+CGPADDR=1` 也拿到了 IP（`bc26.c:177`）→ 支撑 bc260y「QIACT 回 ERROR 也算通过」的放宽设计 |
| `s_fmt2()` / `%f` | **一致（无违规）** | `icm20608.c:103`、`board.h:73`、`json_util.c:90`、`role.c:78` | 全工程 grep `%f|%.1f|%.2f|%lf` 只命中**注释**，无一处实际格式化浮点；四个蜂窝文件里完全没有浮点打印 |

---

## 三、时间预算（M2）

前提：`Uart_Write` 是阻塞整包（uart_app.c:370，超时 1000ms），115200 → **1 字节 ≈ 86.8µs**。
`Uart_Printf` 先 `vsnprintf` 到 100B 栈缓冲再阻塞发（uart_app.c:380-398）。

| 函数 | 最坏路径 | 估算耗时 | 是否超 2ms/1s |
|---|---|---|---|
| `Nb_Task` → `nb_pump_rx` | 最多 4 轮 × 64B 读（860 行），每行到 `+QMTRECV` 后回调 + 一行日志（截 64B） | ≈ 5.6ms（日志）+ 回调（role 侧 JSON 解析，µs 级）+ `Uart_Read` 内存拷贝（µs） | **超 2ms**；≪ 1s |
| `Nb_Task` → `nb_tx_service`/`nb_pub_stage_chunk` | 每轮吐 `NB_TX_CHUNK=16B`（23 行） | 16 × 86.8µs ≈ **1.4ms** | 不超 2ms（设计如此） |
| `Nb_Task` → `nb_task_state` 的日志 | 就绪/重连/失败日志 ≤100B | ≤ 8.7ms | **超 2ms**；≪ 1s |
| `Ec600m_Task` → `ec600m_pump_rx` | 同 NB，`EC600M_LINE_MAX=576`，下行日志截 64B（665 行） | ≈ 5.6ms + 解析 | **超 2ms**；≪ 1s |
| `Ec600m_Task` → `ec600m_tx_service` | 16B/轮（203 行） | ≈ 1.4ms | 不超 |
| `Ec600m_Task` → `ec600m_state_net` | 每 1s 发 `AT+CGATT?`（12B）、每 4s 发 `AT+QNWINFO`（13B），**只入缓冲**（`ec600m_send` 不写串口，168-185） | 排入 ≈ µs | 不超 |
| `Ml307_Task` → `ml307_send_line` | 整行一次 `Uart_Write`（113 行），`AT+MQTTCONN=…` 可到 194B | 194 × 86.8µs ≈ **16.8ms** | **超 2ms**（已实机验收，说明现场 2ms 不是硬墙）；≪ 1s |
| `Cell_Publish`（调用方 role.c:483 每 1s） | 只 `memcpy` 入队（ec600m.c:1192-1222，上限 `CELL_RX_JSON_MAX-1=255`） | µs 级 | 不超 |
| **AT 交互是否非阻塞** | 是。三者都是「命令入缓冲 → 每 Task 吐 16B → 用 `t_tx`/`tx_idle()` 判发完」，状态机每圈最多推进一步；`+QMTOPEN` 分支例外（一次 Task 内连发 2~3 条），但仍只在缓冲空闲时逐条排入 | 每圈 O(1) | —— |
| **单条命令超时值合理性**（相对 TPL5010 1s） | 都远大于 1s 但都**不做阻塞等待**，只做时间戳比较：`NB_ACK_TIMEOUT_MS 3000` / `NB_NET_TIMEOUT_MS 20000` / `NB_OPEN_TIMEOUT_MS 15000` / `NB_PUB_RESULT_MS 5000`；`EC600M_AT_TIMEOUT_MS 12000` / `EC600M_NET_TIMEOUT_MS 30000` / `EC600M_OPEN_TIMEOUT_MS 15000` | 不占 CPU | 只要单圈不阻塞就不致命；本层唯一阻塞源是 UART 发送与日志（见上） |

**结论**：本层把「等待」全做成时间戳比较，符合非阻塞要求；真正超 2ms 的只有 UART 物理发送时长（16B 分片 1.4ms 合规）+ 一行日志/整行 AT（BSP 限制，见 N7）。RTC/看门狗侧无风险。

---

## 四、状态机穷举（M3）

### 4.1 BC260Y：`nb_state_t` × 事件

| 状态 × 事件 | 行为 | 是否会停死/死循环 |
|---|---|---|
| IDLE × 500ms 到 | `nb_begin()` → RUN + 发 `ATE0` | 否 |
| RUN × 收到期望应答 | `nb_step_done()` → `nb_step_next()`（1537-1554），重试计数清零 | 否 |
| RUN × 收到 `ERROR/+CME` | `nb_step_bad()` → `nb_step_retry()`：3 次后 `nb_goto_error()` | 否 |
| RUN × 该步超时（ACK/QIACT/MTOPEN/MTCONN/MTSUB） | 同上，`nb_step_retry("应答超时")` | 否 |
| **RUN × CEREG/CGATT 步无应答** | 每 1s 轮询重置 `t_step`（N1）→ **超时与重试永不触发** | **是：永久停在 cereg/cgatt**（N1） |
| RUN × `+QMTCONN` 只回 2 段 | `f_mtconn` 不置位 → 15s 超时 → 重试 3 次 → ERROR → 5s → 重来 | 否（但永远连不上，N6） |
| RUN × `nb_step_send()` 组包失败（topic 长于 192B） | `nb_step_retry("指令组包失败")` → 3 次 → ERROR | 否 |
| RUN × `+QMTSTAT`（链路被关） | 只有 READY 态才处理（938）；RUN 态忽略 | 否 |
| READY × 任意 | 空实现（1627-1629），全靠 URC | 否（但模块死机时无人发现，靠发布失败兜底） |
| READY × 发布连续失败 3 次 | `NB_PUB_FAIL_MAX` → `nb_goto_error` | 否 |
| ERROR × 5s 到 | `nb_begin()` 重跑全链 | 否（注意：`nb_begin` 从 ATE0 重来，不复位模块） |
| 任意 × `+QMTRECV` | 回调 `s_nb.cb`（927，NULL 有判空），**与当前状态无关** | 否 |
| 发布子状态 WAIT_PROMPT × 无 `>` | 1s 超时 → IDLE（`nb_pub_next` 667-704） | 否 |
| 发布子状态 SENDING × 数据没吐完 | `nb_pub_stage_chunk` 每次只排 16B，UI 轮询 | 否 |

### 4.2 EC600M：`cell_state_t` × 事件

| 状态 × 事件 | 行为 | 是否会停死/死循环 |
|---|---|---|
| IDLE × 5s 到 | → AT，发 `AT\r\n` | 否 |
| AT × `OK` | → NET，发 `AT+CGATT=1`，启动两个轮询计时（1015-1020） | 否 |
| AT × 无 `OK` | 每 500ms 重发 `AT`，12s 后 ERROR | 否 |
| NET × `+CGATT: 1` | → OPEN，`open_step=0`（224）→ 依次 `QMTCFG recv/mode` → `QMTCFG keepalive` → `QMTOPEN` | 否（三条背靠背入缓冲，未逐条等 OK，见下注） |
| NET × 30s 到 | ERROR「注网超时」 | 否 |
| OPEN × `+QMTOPEN: 0,0` | **立即** `enter(CONN)` + 发 `QMTCONN`（706-748）→ 规避 16s 踢链 | 否 |
| OPEN × `+QMTOPEN: 0,<err>` | `open_retry < 2` 则重发 `QMTOPEN`（728-732），否则 ERROR | 否 |
| OPEN × 15s 到 | ERROR | 否 |
| CONN × `+QMTCONN: 0,0[,0]` + OK | → SUB + 发 `QMTSUB` | 否 |
| SUB × `+QMTSUB: 0,1,0` | → READY + 打印就绪 | 否 |
| READY × 无任何 URC（模块死机） | 空实现（1135-1137） | 不会自愈 → 靠 3 次发布失败转 ERROR（1001） |
| READY × 发布失败 3 次 | ERROR → 5s → 重新探活 `AT` | 否 |
| 任意 × `+QMTRECV` | 只认「带主题 5 段」格式，其余返回 -5 并打日志（665-672） | 否（安全失败，但下行会丢） |
| 任意 × `+QMTPUB: …` | 只在 `pub==WAIT_PROMPT/SENDING` 时收（706 行起） | 否 |

**注（EC600M OPEN 段）**：`open_step 0/1/2` 三条指令背靠背入缓冲，中间不等各自 `OK`（1083-1118 只用 `tx_idle()` 把关），与例程「每条等 `OK` 再下一条」不同。Quectel 模组通常顺序处理 AT 队列，误差窗口 ≈ 三条共 62B ≈ 5.4ms；若某固件对并发 AT 敏感，`QMTOPEN` 会回 ERROR，此时按 728-732 重试 2 次后转 ERROR，不会死循环。→ 归第五节确认项（不单独计级）。

---

## 五、必须上板确认

### 5.1 `bc260y.c` 全部 10 条「待实物核对」（行号 / 该处假设 / 若假设错的现象）

| # | 行号 | 该处假设 | 若假设错的现象 |
|---|---|---|---|
| 1 | bc260y.c:272 | `AT+QICSGP=1,1,"CMNET",…`（contextid=1、type=1 IP、APN=CMNET、用户名/密码空、鉴权 1） | 组包被拒回 `ERROR` → 该步 ERROR → 3 次后整链重来，永久不注网 |
| 2 | bc260y.c:294 | `AT+QMTOPEN=0,"host",1883`，端口**不带引号** | 端口带引号被拒 → `+QMTOPEN: 0,<err>` → 重试后 ERROR |
| 3 | bc260y.c:317 | `AT+QMTCONN=0,"client","user","pass"` 三元组顺序 | 顺序错 → `+QMTCONN: 0,0,<非0>` 或 `+CME ERROR` → 连不上 |
| 4 | bc260y.c:340 | `AT+QMTSUB=0,1,"topic",1`（msgid=1、QoS=1） | QoS1 不被接受 → `+QMTSUB: 0,1,<非0>` → 1086-1094 判错 → ERROR |
| 5 | bc260y.c:362 | `AT+QMTPUB=0,0,0,0,"topic"`（qos0/retain0/dup0），payload 等 `>` 后发 | 参数顺序不同 → 直接 ERROR；或误把 payload 当参数吃掉 |
| 6 | bc260y.c:1082 | `+QMTSUB` 可能回 3 段或 4 段，结果码都在第 3 段 | 段位不同 → 成功被判失败（或反之），见 N9 |
| 7 | bc260y.c:1168（`NB_PUB_END_MODE=1` 分支） | 「部分固件」不需 0x1A 收尾 | 真用该分支且模块属 Quectel 系 → payload 永不结束，后续 AT 被当数据吞掉（模块停在数据模式，靠 793-806 补 0x1A 兜底） |
| 8 | bc260y.c:1464 | 注网用 `AT+CEREG?`（不是 `AT+CREG?`/`AT+CEREG=1` 开 URC） | 若模组只支持 `AT+CREG?` → 该步无 `+CEREG` 应答 → 叠加 N1 → **永久停死** |
| 9 | bc260y.c:1477 | `AT+QIACT=1`，**已激活时回 ERROR**（代码把 ERROR 也算通过：1393-1395/1421-1423） | 若已激活时回 `+QIACT: 1,1,...` + OK（而不是 ERROR）→ 当前两分支都收，实际不受影响；但若回 `+CME ERROR` 且无 OK → 也算通过，仍不影响 |
| 10 | bc260y.c:1481 | `AT+CGPADDR=1` 回 `+CGPADDR: 1,"ip"`（**带引号**） | 回不带引号（官方 BC26 例程就是）→ IP 恒空；该步 3s 超时后被跳过（N8），不阻断连网 |

### 5.2 其他必须上板确认项（无例程/手册依据）

1. **BC260Y 默认波特率是否 115200**、是否上电即回显（第 1 步 `ATE0` 的前提）。若波特率不是 115200，`ATE0/AT` 全部无应答 → 12s 内进 ERROR（N1 的影响另计）。
2. **PB2 选通极性**（`board_module.c:10` 注释自承「例程未写，默认低=4G」）：1=NB/0=4G 若反了，`link select nb` 实际把 UART 接到 4G 模块上 → `Nb_*` 全链都会收到 EC600M 的应答。
3. **EC600M 是否需要 `AT+QIACT`/`AT+QICSGP`**：官方 EC20 例程完全不发（自动 PDP），当前 ec600m.c 也不发。若现场电信卡要求手动激活 PDP，`QMTOPEN` 会回 `+QMTOPEN: 0,<err>` 无限重试 → 需补这两步。
4. **EC600M 是否接受背靠背三条 AT**（见第四节注）。
5. **`+QMTRECV` 是否带 `<payload_length>`**：手册写 `[,<payload_length>]` 可选；`recv/mode,0,0,1` 的 `<msg_len_enable>=1` 应保证有，但 ec600m.c:541-545 在缺该字段时直接返回 -5（下行全丢）→ 必须实测一行原始 `+QMTRECV`。
6. **`+QMTRECV` 有无主题**：ec600m 只支持带主题（5 段），bc260y 两种都试；实测若 EC600M 回 4 段无主题，需按 bc260y 的写法扩展。
7. **`+QMTCONN` 是否带 `ret_code`**（N6）。
8. **`+CGPADDR` 是否带引号**（N8/5.1-10）。
9. **`AT+QMTCFG="keepalive",0,60`**（ec600m.c:1098）平台/模组是否接受 60s（官方例程未设，默认 120s）。
10. **ML307 后端下 `Ml307_PublishDemo` 的实际上行内容与频率**（N3/N13），需抓 broker 侧报文确认。
11. **N1 的实测复现**：拔掉 NB 天线/拔卡，观察是否 60s 后仍停在「cereg」且无 ERROR 重连日志 —— 这是本次最高优先级的现场验证项。

---

## 六、已核对无问题

- **`snprintf` 截断判定**：`nb_build_icsgp/open/conn/sub/pub`（bc260y.c:272-369）与 `ec600m_build_open/conn/sub/pub`（ec600m.c:337-391）全部 `if ((n<=0) || ((uint16_t)n >= cap)) return 0U;`，截断被当失败，不会发半条命令。
- **`+QMTPUB` payload 长度上限**：`nb_len_ok` 1..`NB_FRAME_MAX(512)`（398-401）；`ec600m_json_len_ok` 1..`CELL_RX_JSON_MAX-1(255)`（447）；`Ec600m_Publish` 超长直接 false 不计错（1204-1211）；自检 2081-2085/1461-1466 覆盖了「恰好上限通过、上限+1 拒绝」。
- **发布队列边界**：`q[NB_PUB_DEPTH(4)][NB_FRAME_MAX]` / `q[EC600M_PUB_DEPTH(3)][CELL_RX_JSON_MAX]`，队满返回 false（`ec600m.c:1212-1215`），出队用 `(head+1)%DEPTH`，无越界。
- **`memcpy` 边界**：`nb_pub_stage_chunk`（1194）chunk ≤ `NB_TX_CHUNK(16)` 且 `tx` 缓冲 `NB_CMD_MAX+8=200`；收尾 `nb_end_at(chunk)` 写 `tx[chunk]` ≤ 17 < 200。`ec600m_send` 先 `strlen` 再与 `sizeof(s_ec.tx)=200` 比对（176-180）。
- **行缓冲溢出**：`nb_pump_rx`（886-894）/`ec600m_pump_rx`（624）行满置 `line_ovf`，`*_line_flush` 丢弃并打日志，不越界写入，也不会把半行当完整应答。
- **`'\\'` 转义还原**：`ec600m_unescape`（457-495）处理 `\" \\ \/ \n \r \t`，未知转义保留后一个字符，容量判断在写之前（486-489）→ 不会溢出。
- **`+QMTRECV` payload 含 `\"` 时切分**：主题用「行内第一对引号」（523-534），payload 用「最后一个引号」（556 `strrchr`）→ 即使主题或 payload 内含转义引号也不会切错；`declared` 长度只解析不校验（568 明确注释），不会因「声明长度与实际不符」误判。
- **`+QMTOPEN` / `+QMTCONN` / `+QMTSUB` / `+QMTPUB` / `+QMTSTAT` 的 URC 都在 dispatch 里有分支**（bc260y.c:935-1141；ec600m.c dispatch 657-760），无「静默丢弃」。
- **`'>>'` 提示符识别**：只在 `pub==WAIT_PROMPT` 时才置 `prompt_seen`（bc260y.c:872-876），AT 数据流里出现的 `>` 不会误触发发布。
- **`+QMTPUB` ACK 双口径**：`+QMTPUB: 0,0,0`（1104-1114）与裸 `OK`（1121-1125）都认，`v[2]!=0` 判失败。
- **`AT+QMTOPEN` 后 16s 内必须 `QMTCONN`**：ec600m 在 `+QMTOPEN` 分支里立即发（706-748）；bc260y 的 `+QMTOPEN` 分支置 `f_mtopen`（1030-1050），`nb_run` 下一圈就推进到 MTCONN，期间只要没有别的长任务，1 圈 ≤ 几十 ms，远小于 16s —— 合格。
- **`cell.c` 契约对齐**：`Cell_Init/Task/Ready/Publish/SetDownlink/StateStr/Stats/SelfTest` 八个接口与 `cell.h:68-105` 声明一致；`CELL_ENABLE==0` 时全部编成空函数且返回值合理（Publish→false、Ready→false、StateStr→"OFF"、SelfTest→0），role.c 侧无需改代码。
- **role.c 调用契约**：`Role_Task` 只在 `RadioLink_Active(RL_MOD_4G)` 时调 `Cell_Task()`（role.c:636-639），`Role_Gateway` 只在 Active 时 `Cell_Publish`（476/501），不存在「4G 未占用 UART 却仍读写 UART4」的双主问题。
- **`link select` 与串口归属**：`RadioLink_Select` 先 `Uart_FlushRx` 再切 PB2（radiolink.c:258-285），切完新 owner 的 `init()` 会再 flush（bc260y.c:1661 / ec600m.c:1174），不会把上一模块的残留字节喂给新模块。
- **`%f` 全工程零违规**（四个蜂窝文件连浮点变量都没有；`s_fmt2` 在 icm20608.c:103 是定点实现，用法正确）。
- **无 `malloc/free`、无递归、无无界 `while`**：`nb_pump_rx`（bc260y.c:860）与 `ec600m_pump_rx`（ec600m.c:580 起）都是「最多 4 轮 × 64B」有界循环；ml307.c:641 的 `while ((n = Uart_Read(...)) > 0U)` 以「读空」为界（单轮最多 `UART_RX_BUF_SIZE=1024` 字节），不会永久自旋，但**没有轮数上限**（若模块持续流式输出，该 Task 可能比 2ms 长得多）—— 属 ml307 既有的小隐患，记在此处备查。
- **`Timer_Expired` / `Timer_Timeout` 语义**（简报约束 6）：本层没直接用这两个 API，全部自己用 `(uint32_t)(now - t) >= ms` 判断，无混用风险；ml307.c:814 的 `Timer_Expired` 用法符合「周期语义」（不补触发）。
- **CI/编译面**：四个文件无 `#warning`、无 `// TODO` 遗留、无注释掉的死代码块；`bc260y.c` 的 `NB_PUB_END_MODE` 两分支都编译得过（`#if` 常量）。
