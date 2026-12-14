# L3b 无线驱动（WiFi / BLE / ZigBee）审计结论

审计对象（逐个完整读过，未修改任何源码）：
- `Application/Middle/Radio/WiFi/esp12.c`（1642 行）+ `esp12.h`（154 行）
- `Application/Middle/Radio/BLE/ble.c`（388 行）+ `ble.h`（87 行）
- `Application/Middle/Radio/ZigBee/zigbee.c`（1287 行）+ `zigbee.h`（168 行）
- 交叉核对：`Application/BSP/RadioLink/radiolink.c/.h`、`Application/BSP/UART/uart_app.c/.h`、
  `Application/BSP/Board/board.c`（Timer 语义）、`board_module.c`、`Core/Src/main.c`、`App/Cli/cli.c`、
  `App/Role/role.c`（回调挂接）
- 例程基准（UTF-8 副本）：`.tmp_ref_utf8/07_..._esp12.c`、`08_..._ble.c`、`09_..._zigbee.c`

**级别统计：P0 = 0，P1 = 9，P2 = 13。**

> 说明：三条新无线链路目前都只由 CLI `link select/send` 按需切换（`radiolink.h:56` 默认
> `RL_CFG_WIFI_BLE_SLOT = RL_MOD_NONE`），不在开机角色路径上，因此没有“上电必现”的 P0；
> 但只要用户把某路选起来，下列 P1 都会在具体场景下出现。

## 一、问题清单（按级别排序）

| 编号 | 级别 | 位置(file:func:line) | 现象 | 后果 | 证据/复现 | 建议修法 |
|---|---|---|---|---|---|---|
| P1-1 | P1 | esp12.c:esp12_tp_urc:700-723（调用 751） | 透传模式判 URC 只拿“本批第一个字节”与 `"CLOSED"`/`"WIFI DISCONNECT"` 比，ESP-AT 的断链 URC 实际以 `\r\n` 开头 | 断链后 `ev_closed` 永不置位，`READY` 一直保持：上层继续把业务数据写进已关闭的 socket，模块已回 AT 模式会把数据当 AT 指令；且不会自动重连，只能 CLI 手动 `link select` | `if (memcmp(buf, k_urc[i], len) == 0)`（713）；`s_w.tp_join` 只在进透传的第一批剥前导 CRLF（737-744），之后不再剥 | 先跳过批首的 `\r\n`/空格再匹配；或把 URC 识别改成跨批的小状态机；另加“READY 下连续 N 次发送无 SEND OK/长时间无 RX”超时回退 |
| P1-2 | P1 | esp12.c:esp12_enter:214-217 + esp12_sm:1231-1254 | AP 模式 `AT+CIPSERVER` 的 `OK` 与客户端 `0,CONNECT` 若落在同一次 64B 读里，`esp12_wait` 先返回成功，`esp12_enter(WAIT_PEER)` 又把 `ev_conn` 清成 false | `s_w.peer=true` 但 `WAIT_PEER` 只看 `ev_conn`（1250），永远等不到新的 CONNECT → 网关从此停在 `peer`，WiFi 收发全停 | `s_w.ev_conn = false;`（215）；`case ESP12_ST_WAIT_PEER: if (s_w.ev_conn)`（1249-1250）；`s_w.peer` 全文件仅写不读 | `WAIT_PEER` 里改用 `if (s_w.ev_conn \|\| s_w.peer)`；或 `esp12_enter` 对 WAIT_PEER 不清 `ev_conn`；更稳的是进 WAIT_PEER 后主动按链路号发一次 `AT+CIPSTATUS` 确认 |
| P1-3 | P1 | esp12.c:esp12_sm_exit_tp:1105-1143 | 退出透传的“静默 1s”只检查发送队列空 + 1s 未写串口（`t_quiet` 只在写时更新），完全不看 RX；ESP-AT 要求 `+++` 前后串口上没有数据 | 对端持续下发时 `+++` 不生效，模块仍在透传；随后下发的 `AT+CIPMODE=0` 被当成业务数据发到 TCP 对端，状态机却转 `AT_OPEN` → 协议错位 + 脏数据 | `if ((s_w.q_cnt == 0U) && (Timer_Timeout(&s_w.t_quiet, ESP12_TP_QUIET_MS)`（1112）；`Uart_Write(... "+++", 3U)`（1114）；`esp12_wait(..., "AT+CIPMODE=0")`（1133） | 静默判定同时要求 `Uart_Available()==0` 且最近 N ms 无 RX；`+++` 后若 1.5s 内没看到 `OK`/`>` 就放弃退出并回 READY（不要盲目发 CIPMODE=0） |
| P1-4 | P1 | esp12.c:esp12_tx_tcp:931-932（ipd_link 赋值 645） | AP 多客户端下回复目标恒用**全局** `s_w.ipd_link`，它表示“最后一条 +IPD 来自哪条链路” | 节点 A 上报后、B 也上报过，则给 A 的应答会发到 B；网关角色（`esp12.h:9-12`）多客户端必错 | `esp12_build_cipsend(s_w.cmd, ..., s_w.ipd_link, f->len)`（931-932）；`s_w.ipd_link = link;`（645） | 发送队列条目里带目的 link（或按队列项记录），不要用全局“最后发送者”；或明确只支持单客户端并在 `READY` 拒绝第二路 CONNECT |
| P1-5 | P1 | ble.c:ble.c:270-273 + 219-237 | `Ble_Ready()` 只看 `s_state==READY && s_at==IDLE`，而 READY 是 3s 定时器数出来的；没有 AT 探活，唤醒串发出后也不校验模块是否醒来 | 模块没焊/选通错/唤醒串丢失时仍报 `ready`，`Ble_Send` 全部写进串口黑洞；上层（CLI/未来角色）无法区分“通”和“没通” | `return (s_state == BLE_ST_READY) && (s_at == BLE_AT_IDLE)`（272）；`BLE_ST_WAKE_WAIT` 到点直接 `s_state = BLE_ST_READY`（231-236） | 进 READY 前用一条 `AT`（或模块识别命令）探活，失败重发唤醒串并计数；`Ble_Ready` 增加“探活通过”标志 |
| P1-6 | P1 | ble.c:ble_tx_drain:94-104 + BLE_TXQ_SIZE:25 | 每圈把队首帧一次性 `Uart_Write`，单帧可达 256B，115200 8N1 下阻塞约 22ms | 违反“Task 单次 < 2ms”硬约束；主循环被拉长 22ms，影响同圈其它外设节拍（尚未到 1s 看门狗线） | `Uart_Write(BLE_UART_CH, s_q[s_q_tail], s_q_len[s_q_tail]);`（100）；`#define BLE_TXQ_SIZE 256U`（25）；`HAL_UART_Transmit(..., UART_TX_TIMEOUT)`（uart_app.c:370） | 像 ESP12 一样按片发（每圈 ≤16B，`tx_off` 记账），或把 `BLE_TXQ_SIZE` 降到 32B 并在头文件写明 |
| P1-7 | P1 | esp12.c:312-314、261-263、758-762 | `ESP12_LOG_EN` 默认 1，状态切换/每条 AT 指令/透传 RX 都在 Task 路径 `Uart_Printf`（100B 栈缓冲、阻塞发送） | 单次状态日志约 1.5~2ms，AT 指令日志（CWJAP 行 ~60 字符）约 5ms，透传 echo 再叠 2.5ms → 与文件头“Task 单次 <2ms”（14 行）自相矛盾 | `Uart_Printf(UART_Debug, "[WIFI] TX %s\r\n", cmd);`（313）；`Uart_Printf(UART_Debug, "[WIFI] -> %s\r\n", ...)`（262）；`esp12_log_hex`（1041-1042） | 定版把 `ESP12_LOG_EN` 置 0；保留日志时改成“置标志 + 主循环空闲时打印”，或只打前 8 字节 |
| P1-8 | P1 | zigbee.c:zg_handle_report:429-432 | 第一次收到任意 0x82 上报就把 `dst` 从广播 `0xFFFF` 永久改成该帧源地址（单播），之后不再回广播 | 多节点网关只给“第一个上报的节点”发数据，其余节点收不到；只有 CLI `Zigbee_SetDstAddr` 能救（当前无 CLI 调用） | `if (s_zg.dst == ZIGBEE_ADDR_BCAST) { s_zg.dst = ((uint16_t)p[4] << 8) \| p[3]; }`（429-432）；`Zigbee_SetDstAddr` 无调用者 | 学地址只用于“回该节点的应答”，不要改全局 dst；或学地址后仍周期性回广播/按节点分别记账 |
| P1-9 | P1 | radiolink.c:403-423 + esp12.c:765-768、ble.c:264-267、zigbee.c:437-440 | 全工程没有一处调用 `RadioLink_SetRxHandler`（grep 仅命中定义与转发），三个驱动的 `s_cb` 永远是 NULL | WiFi 的 +IPD/透传数据、BLE 透传数据、ZigBee 的 0x82 用户数据全部在驱动里被算完长度后丢掉；“可收”功能实际不可用（若本轮要求真的收数据，此条应升 P0） | `if (s_w.cb != NULL) { s_w.cb(buf, n); }`（765）；`if (s_zg.cb != NULL) { s_zg.cb(data, dlen); }`（437）；`RadioLink_SetRxHandler` 定义（403）但 role.c 只挂了 `LoRa_SetRxHandler`（143/335/616） | 明确由谁消费：CLI 加 `link rx` 打印 / Role 里按角色挂回调，并在 `RadioLink_Select` 后重挂；注意 `Zigbee_Init` 会清 cb（见 P2-1） |
| P2-1 | P2 | zigbee.c:Zigbee_Init:894 | `memset(&s_zg, 0, sizeof(s_zg))` 把 `cb` 也清掉；BLE 的 `Ble_Init` 则显式保留 `s_rx_cb` | 重选 ZigBee 后接收回调静默丢失（现在没挂所以是潜伏问题；一旦按 P1-9 修就会踩） | `memset(&s_zg, 0, sizeof(s_zg));`（894）；`cb` 成员（156）；对照 ble.c:60-61 的 `s_rx_cb` 不在清零范围 | 像 `Esp12_Init`（1328-1334）一样先存 `cb` 再 memset 回填 |
| P2-2 | P2 | zigbee.c:Zigbee_Send:957-984 | 不检查 `Zigbee_Ready()`/状态，离线也入队（深度 8），队首只在 `READY` 才发（867） | 未入网期间最多攒 8 帧旧数据，入网瞬间集中补发；与 WiFi（esp12.c:1423）、BLE（ble.c:293）直接拒绝的语义不一致 | `if (s_zg.q_cnt >= ZIGBEE_TXQ_DEPTH) { s_zg.tx_drop++; return false; }`（970），函数内无状态判断；`if (s_zg.state != ZG_ST_READY) return;`（867） | 入口加 `if (!Zigbee_Ready()) return false;`，或文档明确“离线缓存”语义 |
| P2-3 | P2 | zigbee.c:zg_txq_poll:858-883 | ZCL 数据帧与命令应答共用串口；发数据时不看 `s_zg.cmd.active`；`tx_ok++` 在 `Uart_Write` 返回后就加 | 数据帧可能插到“命令已发、等 0x00/0x05 应答”的中间；`tx_ok` 只代表写进串口，不代表对端收到（参考例程对 ZCL 发送是等 0x02/0x0F 应答的，09:339） | `Uart_Write(ZIGBEE_UART_CH, s_zg.tx, flen); ... s_zg.tx_ok++;`（878-882）；无 `zg_cmd_idle()` 检查 | 发数据前 `if (s_zg.cmd.active) return;`；`tx_ok` 改名 `tx_written`，或按参考例程等 0x02/0x0F 应答再计数 |
| P2-4 | P2 | zigbee.c:zg_dispatch:448-455 | `len` 最小允许 2（ZG_PAYLOAD_MIN，349），此时 `p[1]` 是校验字节而不是 CmdCode，仍参与 `type/code` 匹配 | 极小概率把噪声帧误认成正在等待的命令应答（如 chk 恰为 0x00/0x05），状态机提前推进 | `uint8_t type = p[0]; uint8_t code = p[1];`（452-453）；`(b < ZG_PAYLOAD_MIN)` 允许 2（349） | 最小长度改 3（type+code+chk），`len<3` 直接丢；`zg_dispatch` 入口再判一次 |
| P2-5 | P2 | esp12.c:esp12_ipd_header:420-464 | 长度累加上限写 `v < 100000U`，最后 `*decl = (uint16_t)v` 强转 | 声明长度 >65535 时帧长回绕，后续字节计数全错、重同步丢帧（ESP8266 单帧通常 ≤2048，属边界防御） | `while (... && (v < 100000U))`（420）；`*decl = (uint16_t)v;`（464） | 上限改 65535，或超过 `ESP12_FRAME_MAX` 直接判非法头并丢弃 |
| P2-6 | P2 | esp12.c:esp12_rx_transparent:737-749 | `tp_join` 只剥**第一批**批首的 `\r\n`/空格；若用户数据本身以 0x0D/0x0A/0x20 开头会被吞 | 二进制协议/带前导空格的文本首字节丢失（不是每次，取决于进透传后第一批内容） | `while ((n > 0U) && ((buf[0] == '\r') ...)) { buf++; n--; }`（740-743） | 只剥固定的 `"\r\n> "` 序列（最多 4 字节），不要按字符类别随便剥 |
| P2-7 | P2 | esp12.c:esp12_enter:242-250 + 1269-1288 | `READY` 时 `tx_off` 归零；链路断时已发出的半帧仍留在队首（`tx_off>0`） | 重连后整帧从头发，前半段重复发给对端（数据重复，不是丢） | `s_w.tx_off = 0U;`（246）；断链只 `esp12_rewind`（1278），`tx_abort/tx_done` 之外不清半帧 | 进 READY 前把“半帧”整条出队并记 `drop`，或记录 `tx_off` 续发（需协议允许半包） |
| P2-8 | P2 | ble.c:Ble_AtCmd:335-346 + ble_at_collect:119-131 | 发 AT 前只清 `s_at_reply`，不 `Uart_FlushRx`；`+++` 若回 `OK` 会留在 1KB 环形缓冲里，进入 WAIT 后被 `strstr("OK")` 立即命中；另外 reply 满 80B 时 `s_at_reply_len=0` 但未先写 `'\0'`，`got==0` 时会读旧串 | AT 命令没执行就拿“OK”收工（随后 `AT+EXIT`），`Ble_LastReply` 也可能是上一条残留 | `if ((strstr(s_at_reply, "OK") != NULL) \|\| ...)`（152）；`s_at_reply_len = 0U;` 后未置 `s_at_reply[0]='\0'`（122）；`Uart_Write(... "+++", 3U)`（344） | `Ble_AtCmd` 里先 `Uart_FlushRx`；进 WAIT 时清空 reply 并置 `[0]=0`；OK 判定改行首精确匹配 |
| P2-9 | P2 | ble.c:321-348 | AT 只发一次、400ms 内匹配子串 `"OK"`，超时也照样 `AT+EXIT`；例程是 15 次×100ms 且要求恰好 4 字节 `OK\r\n`（08_ble.c:51-85） | 个别模块回显慢/回 `+OK`/回多行时行为与例程不同；属于简化但注释未写明 | `Timer_Timeout(&s_t_at, BLE_AT_REPLY_MS)`（152）；`strstr(s_at_reply, "OK")`（152） | 至少 2~3 次重试；匹配改 `strncmp(line,"OK",2)`；头注释补“差异说明” |
| P2-10 | P2 | ble.c:ble.h:43 vs ble.c:25 | 头文件写 `len（<= 512）`，实际 `BLE_TXQ_SIZE 256`，`Ble_Send` 超过 256 返回 false | 上层按 512 组包会静默失败 | `#define BLE_TXQ_SIZE 256U`（25）；`len > BLE_TXQ_SIZE` 拒绝（78） | 文档改 256，或两边统一 |
| P2-11 | P2 | ble.c:Ble_Send:291-299 | 队列满/未就绪都只 `return false`，未就绪写 `s_info`，满队不写任何 Info（ESP12 记 `txq full`，ZigBee 记 `tx_drop`） | 现场排查只能看到“没发出去”，不知道是满还是没就绪 | `s_q_cnt >= BLE_TXQ_DEPTH` 在 `ble_tx_enqueue` 直接 false（78-81），无计数 | 加 `s_drop_cnt` 并在 `Ble_Info` 里显示；满队也写 `s_info` |
| P2-12 | P2 | radiolink.c:RadioLink_Select:258-269 + cli.c:1287-1295 | 1) `link select none` 能被 `ParseMod` 解析（478-481），但 `desc_find(RL_MOD_NONE)` 返回 NULL → Select false；2) 目标已是 owner 时直接返回 true，无法强制“重新复位该模块”（模块死机时 CLI 的恢复手段只有切走再切回） | CLI 提示成功/失败与实际语义不符；现场复位模块要多一步 | `if (d == NULL) return false;`（262）；`if (s_owner[d->slot] == mod) return true;`（266） | `RadioLink_Select` 增加 `force` 或单独 `RadioLink_Restart(mod)`；`select none` 明确报“不支持” |
| P2-13 | P2 | zigbee.c:zg_handle_report:423-440 | 0x82 的 `dlen = len - 15` 未与 `ZIGBEE_USER_MAX(64)` 比对，最长可给回调 81 字节；`Zigbee_Send` 发送侧却限 64 | 一旦按 P1-9 挂上回调，若上层按 64B 缓冲拷贝就会越界（目前 cb==NULL 潜伏） | `dlen = (uint16_t)(len - ZG_ZCL_HDR - 1U);`（435）；`ZIGBEE_USER_MAX 64`（zigbee.h:36） | `if (dlen > ZIGBEE_USER_MAX) 截断或丢帧`，并在头文件写明回调最大长度 |

## 二、一致性对照（与官方例程）

例程行号均指 `D:\All_projects\Get_ready\.tmp_ref_utf8\` 下的 UTF-8 副本。

| 模块 | 档(一致/等价/差异) | 例程依据(file:line) | 说明 |
|---|---|---|---|
| ESP12 复位 + 稳定 | 等价 | 07_..._esp12.c:38-47 | 例程：RST 高 200ms → 低 → 800ms + 1000ms = 1800ms。我方：RadioLink 200ms 脉宽（radiolink.h:66）+ 50ms settle（radiolink.h:74）+ `ESP12_SETTLE_MS 800`（esp12.c:25），850ms 后开始 AT 探活，5 次×1s（39、1172-1182）最多覆盖到 ~5.85s。**等价性论证**：例程等的是“模块启动打印完”，我方等的是“AT 有回”，后者是前者的超集；最坏多花 4s，但每一步都 <1s 且有重试，不会漏判。 |
| ESP12 STA AT 序列 | 一致 | 07:221-251 | AT → CWMODE=1 → CWJAP → CIPMUX=0 → CIPSTART → CIPMODE=1 → CIPSEND；命令字节逐条相同（esp12.c:48-53、227-228、237-238、1059、1076、1173）。超时放宽（CWJAP 例程 5s，我方 15s×3），属等价。 |
| ESP12 AP 流程 | 一致 | 07:341-369 | CWMODE=2 → CWSAP → CIPMUX=1 → CIPSERVER=1,port → 等 `n,CONNECT`；参数顺序/字节相同（esp12.c:223-225、234-235、48-53、1249）。差异：例程等 30s 失败返回，我方无限等（1249-1259），见状态机表。 |
| ESP12 `+IPD,<link>,<len>:` 解析 | 一致 | 07:134-210（case 5/6 的 `,` 与 `:`） | 必须见到 `:` 才结束头（esp12.c:631）；单连接 `+IPD,<len>:`、多连接 `+IPD,<link>,<len>:` 都支持（431-456）。**跨包**：头按字节攒进 `s_w.ln`，数据段用 `ipd_remain` 逐字节计数（612-628），len 与数据分两次到达不会错。 |
| ESP12 发送（AP/CIPSEND） | 等价 | 07:301-339 | 命令格式 `AT+CIPSEND=<link>,<len>`（866）与例程 `AT+CIPSEND=0,%d`（301）一致；等 `>` 500ms、等 `SEND OK` 500ms → 我方 3000ms / 5000ms（31-32），超时更宽。例程等的是 `strstr(">")`，我方是单字节 `>` 置 `ev_prompt`（675-680），等价。 |
| ESP12 退出透传 `+++` | 等价（有缺陷） | 07:374-379 | 例程 delay 1200 → `+++` → delay 1200；我方 1000ms 静默 → `+++` → 1000ms 静默 → `AT+CIPMODE=0`（1112-1133）。ESP-AT 要求前后各 ≥1s，**窗口满足**（比例程少 200ms 余量）；但静默只看 TX 不看 RX，见 P1-3。 |
| ESP12 阻塞改非阻塞 | 差异（我方修正，正确） | 07:52-74、91-115、266-336 | 例程 `while(cuntdelay<timeout) delay_ms(1)`，CWJAP 一次可卡 5s、AP 发送可卡 20+500+500ms，必然触发 TPL5010（约 1s）。我方改成 `Timer_Timeout` 推进（324-366、1150-1315），无 `Delay_Ms`。**推翻例程**理由：硬约束 2（主循环 <1s）。 |
| ESP12 大帧 | 差异 | 07:194-204（无长度上限，逐字节转发） | 例程不限长、直接转 USART1；我方 512B 上限（61），超长整帧丢并记 `ipd too long`（475-479）。属资源受限下的有意取舍，需上板确认服务器最大包长 ≤512。 |
| BLE 硬件/复位/唤醒 | 一致 | 08_..._ble.c:7-37 | PB0=1 选通（board_module.c:33-35）、PE8 高 500ms（radiolink.h:67）、释放后 3×1s（例程 31-33 / 我方 RadioLink 50ms + `BLE_BOOT_MS 3000`，ble.c:22）、42 字节唤醒串（ble.c:20 与例程 35 完全相同）、再等 1s（`BLE_WAKE_WAIT_MS 1000`，ble.c:23）。 |
| BLE 唤醒串长度 | 一致 | 08:35 + 注释“发送30字节及以上唤醒” | `"1234567890"×4 + "\r\n"` = 42B ≥ 30；`Ble_SelfTest` 还专门断言 `strlen >= 30`（ble.c:360）。 |
| BLE AT 序列 | 差异 | 08:43-86 | 例程：`+++` → 500ms → 命令 → 最多 15 次×100ms，要求恰好 `OK\r\n`（4 字节）→ 成功才 `AT+EXIT`。我方：`+++` → 500ms → 命令 → 400ms 子串 `OK` → 无论成败都 `AT+EXIT`（152-157）。差异点：重试次数、匹配精度、失败语义；方向合理（不阻塞），但缺重试，见 P2-9。 |
| ZigBee 帧格式 `0x55\|len\|payload\|chk` | 一致 | 09_..._zigbee.c:13-18、189-193、336-339 | `len = payload + 1`（含 chk）：读状态 `55 03 00 00 00`（例程 14 / 我方 71）、设类型 `55 04 00 05 02 07`（例程 189-193 / 我方 237-245）、ZCL `buf[1]=payload_idx`（例程 337 / 我方 314-316）。 |
| ZigBee 异或校验范围 | 一致 | 09:45-53、334-335 | 例程 `Zigbee_CalcXor8(payload, payload_idx)`，覆盖 CmdType+CmdCode+CmdData，不含 0x55/len，chk 追加在 payload 尾。我方 `zg_xor8(payload, plen)`（206-216、228）相同；接收侧按“payload+chk 异或为 0”校验（376）。注：例程接收端**不校验**，我方加严，见“必须上板确认”。 |
| ZigBee 读状态/设备角色/PANID/开配网/退网 命令字节 | 一致 | 09:14、16、184-194、272-283、450-460 | 逐字节相同；自检 `Zigbee_SelfTest` 1-4 项已做字节比对（zigbee.c:1146-1168），PANID 高字节在前（258-259 对应例程 276-277）。 |
| ZigBee ZCL 发送 14 字节头 | 一致 | 09:313-340 | `02 0F 00 dst_lo dst_hi 01 00 00 08 FC 00 20 00 00` + data + chk，逐字节相同（zigbee.c:296-312），自检第 11 项校验偏移 16 落数据（1268）。 |
| ZigBee 0x82 上报解析 | **差异/不知道** | 09:346-369（例程只打印类型，不解析字段） | 我方假定“0x82 帧头 14 字节、数据从 payload[14] 起、源短地址在 p[3..4] 低字节在前、len 含 chk”（zigbee.c:31、434-435、431）。例程**没有任何 0x82 字段解析**可对照，属推断，必须上板确认（见第五节）。 |
| ZigBee 命令重试 | 差异 | 09:108-175（200ms×20） | 我方 300ms×3（34-35、522-542）。论证：单条命令最坏 1.2s 失败回退，整轮 5s 重来（39），不会卡死；但模块忙时可能比例程更早放弃。 |
| ZigBee 入网流程 | 等价 | 09:222-304 | 读状态 →（已组网：只开窗）/（未组网：设类型 → 设 PANID → 开窗）；我方多两件事：60s 未入网补开一次窗（772-779）、READY 后 30s 健康检查（802-805）。**等价性论证**：判定条件同为 `net_status==0x00 / 0x22 / 其他`（630-642 对应例程 237-257），配置顺序相同；额外轮询只增加观测，不改变入网结果。 |
| ZigBee 复位脉宽 | 一致 | 09:538-546 | 例程 20ms 高脉冲；`RL_CFG_RST_ZIGBEE_MS 20`（radiolink.h:69），RadioLink 非阻塞实现（radiolink.c:311-325）。 |
| ZigBee 透传模式 | 差异 | 09:476-510（例程支持进/出透传） | 我方未实现 E18 透传模式，只用命令模式 ZCL（zigbee.c:286-317）。属功能裁剪，注释未声明；若现场只需点播命令模式则无影响。 |

## 三、时间预算（M2）

115200 8N1 每字节 86.8µs；`Uart_Write` 是 `HAL_UART_Transmit` 阻塞发送（uart_app.c:370），
`Uart_Printf` 先 `vsnprintf` 到 100B 栈缓冲再阻塞发（uart_app.c:380-398）。

| 函数 | 最坏路径 | 估算耗时 | 是否超 2ms/1s |
|---|---|---|---|
| `Esp12_Task` | 状态切换：`esp12_enter` 打状态行 + `esp12_wait` 发 AT 打命令行 | ~20B + ~60B ≈ 7ms | **超 2ms**（日志路径，P1-7）；远小于 1s |
| `Esp12_Task` | 透传发一帧 | 16B = 1.4ms | 不超 |
| `Esp12_Task` | 64B RX + 逐字节解析 + 16B 日志 | ≈1.5~2.5ms | 临界（echo 开时超） |
| `Ble_Task` | 队首帧 256B 一次写出 | 22.2ms | **超 2ms**（P1-6）；<1s |
| `Ble_Task` | 唤醒串 42B（仅 BOOT 后的那一次） | 3.6ms | 超 2ms（一次性） |
| `Ble_Task` | 常规：64B 读 + AT 收集 | <0.1ms | 不超 |
| `Zigbee_Task` | 发一帧 ZCL（14 头 + 64 数据 + chk = 81B） | 7.0ms | **超 2ms**；<1s |
| `Zigbee_Task` | 4×32B 解析 + 单条 9B 命令重发 | <0.2ms + 0.8ms | 不超 |
| `RadioLink_Task`（三个 owner 各调一次） | 三者最坏叠加 | ≤ ~22ms（BLE 主导） | <1s，不触发 TPL5010；但违反 2ms 设计口径 |
| 主循环一圈 | 含上述 + 其它任务 | 最坏约 25~30ms | <1s，无看门狗复位风险 |

结论：**1s 看门狗线全部安全；2ms 口径在 WiFi 日志、BLE 长帧、ZigBee 长帧三处被突破**，
按硬约束 2 应算 P1（不是 P0，因为没有 `HAL_Delay`/复位风险，只影响同圈节拍）。

## 四、状态机穷举（M3）

### ESP12（STA / AP 共用，`ESP12_MODE_AP=0`）

| 状态 × 事件 | 行为 | 是否会停死/死循环 |
|---|---|---|
| IDLE × Task | 立即 `enter(SETTLE)` | 否 |
| SETTLE × 800ms | → AT_PROBE | 否 |
| AT_PROBE × 5 次均无 OK | `rewind(SETTLE)`，cycle>3 → FAIL | 否；模块没焊会 5s 一轮空转 |
| AT_PROBE × 模块一直回垃圾 | 行缓冲满即清（682-690），继续 5 次 | 否 |
| SET_MODE/JOIN/MUX × ERROR/超时 | 重发至 max_try，再失败 rewind 上一步 | 否 |
| JOIN × 密码错（+CWJAP:code） | 记 info/err，3 次后 rewind(SET_MODE) | 否 |
| OPEN_LINK × `ALREADY CONNECT` | `ev_conn` → TO_TP/WAIT_PEER | 否 |
| OPEN_LINK × OK+CONNECT 同批 | 见 P1-2：AP 进 WAIT_PEER 后丢 CONNECT | **会（AP 专用）** |
| WAIT_PEER × 无客户端 | 每 10s 刷 info，无限等 | 设计如此，`Ready` 永远 false；不占 CPU |
| TO_TP × 无 `>` | 2 次后 rewind(OPEN_LINK) | 否 |
| READY × 链路断（`CLOSED` 行） | STA：rewind(OPEN_LINK)；AP：回 WAIT_PEER | 否 |
| READY × 透传 URC 带 `\r\n` | 见 P1-1：`ev_closed` 不置 | **会（STA 透传断链）** |
| READY × 目标链路断但无任何提示 | 永久 READY | 设计缺陷：无发送失败/心跳超时回退 |
| EXIT_TP × 对端持续发数据 | `+++` 失效，仍发 CIPMODE=0 | 不死，但状态与模块实际不符（P1-3） |
| EXIT_TP × CIPMODE=0 无 OK | 2 次后 rewind(OPEN_LINK) | 否 |
| AT_OPEN × 链路断 / want_enter | rewind / TO_TP | 否 |
| FAIL × 5s | cycle=0 → SETTLE | 否 |

### BLE

| 状态 × 事件 | 行为 | 是否会停死/死循环 |
|---|---|---|
| BOOT × 3s 到 | 写 42B 唤醒串 → WAKE_WAIT | 否；写失败无从感知（Uart_Write 无返回） |
| WAKE_WAIT × 1s 到 | 丢 64×16B 残渣 → READY | 否 |
| READY × 无模块 | 永远 READY（P1-5） | 逻辑上“停死”在伪就绪态 |
| AT_ENTER × 500ms | 发命令 → WAIT | 否 |
| AT_WAIT × OK/400ms | 发 `AT+EXIT` → EXIT | 否；残字节可能误判 OK（P2-8） |
| AT_EXIT × 300ms | FlushRx → AT_IDLE | 否 |
| 任意态 × `Ble_AtCmd` 重入 | 返回 -1 | 否 |
| 任意态 × 队列满 | `Ble_Send` false | 否（丢弃，P2-11） |

### ZigBee

| 状态 × 事件 | 行为 | 是否会停死/死循环 |
|---|---|---|
| SETTLE × 到点 | → STATUS | 否 |
| STATUS × 应答 | `after_status`：已组网→READY；开过窗/入网中→WAITJOIN；否则 DEVTYPE | 否 |
| STATUS/DEVTYPE/PANID/OPENJOIN × 无应答 | 300ms×3 后 `zg_fail` → SETTLE 1s（>20 次后 5s） | 否；模块没焊会长期空转并刷 err |
| WAITJOIN × 无网络 | 10s 读一次状态；60s 补开一次窗；之后永久 10s 轮询 | 不占 CPU，但**无最终放弃/无 FAIL 态**，`Ready` 永远 false |
| WAITJOIN × 应答但 net 非 0x00 | 继续轮询 | 否 |
| READY × 健康检查无应答 | 记 `health no ack`，仍留 READY | 否；但 `net_status` 要等下一次读状态才更新，最长 30s 内仍会发数据到失效网络 |
| READY × 掉网 | `join_opened=1` → WAITJOIN | 否 |
| 半帧 × 300ms 无新字节 | 丢弃，等下一个 0x55（845-850） | 否 |
| 帧头 0x55 + 长度 96 但数据不足 | 最多吞 96B 后校验失败重同步 | 否；可能吞掉紧随的好帧（标准代价） |
| 命令应答丢失/迟到 | 重发 3 次；迟到应答会被下一条同 type/code 命令认领 | 否（P2-4 相关） |

## 五、必须上板确认

1. **ZigBee 0x82 上报帧布局**：`len` 是否含 chk、chk 是否 payload-only 异或、数据是否从
   payload[14] 开始、源短地址是否在 p[3..4]（低字节在前）。例程 `09_..._zigbee.c:346-369`
   只打印类型，没有字段解析，我方 `zigbee.c:431/434-435` 是推断，**不能当结论**。
2. **ZigBee 模块是否对 ZCL 数据帧回 `0x02/0x0F` 应答**：若回，当前 fire-and-forget（P2-3）会
   把该应答当成“当前等待命令”的应答（type/code 不同一般不会误配，但会占串口/影响时序）；
   若不回，则 `tx_ok` 语义只能是“已写出”。
3. **ESP-AT 断链 URC 的实际字节**：透传模式下是 `"\r\nCLOSED\r\n"` 还是别的形式？是否与用户数据粘连？
   （决定 P1-1 的修法：跳 CRLF 还是做跨批匹配。）
4. **ESP-AT `+++` 的静默要求**：现场对端是否会在 CLI 退出透传期间持续发送？若会，P1-3 必现。
5. **RC6621A（BLE）对 `+++` 是否回 `OK`**、AT 命令是否回显命令原文：决定 P2-8 的误判概率。
6. **BLE 唤醒串发出后模块是否必醒**（42B 是否足够、3.05s 是否够）：若不够，P1-5 的伪 ready 是必现的。
7. **ESP-AT `+IPD` 单帧最大长度**是否 ≤ `ESP12_FRAME_MAX(512)`：超过会被整帧丢弃（esp12.c:475-479）。
8. **WiFi AP 是否真的要支持多客户端**：决定 P1-4（全局 ipd_link 路由）是 P1 还是可接受。
9. **三条链路的 RX 由谁消费**：目前 `RadioLink_SetRxHandler` 无调用者（P1-9），需确认是本轮未接完
   还是设计上只做发送。

## 六、已核对无问题

- **`strcpy` 逐条**（ble.c:165/206/226/235/295/317/340/362）：目标分别是 `s_info[48]`（7 处）与
  `s_at_cmd[48]`（1 处）；前 7 处源为 ≤18 字节字面量，安全；`ble.c:340 strcpy(s_at_cmd, cmd)` 之前有
  `if (strlen(cmd) >= BLE_AT_CMD_MAX) return -1;`（335-338），即最长 47+NUL，**不会溢出**。
  `Ble_AtCmd` 目前没有调用者，上限由驱动自己兜住（不依赖上层长度）。
- **所有 memcpy/数组写边界**：`ble_tx_enqueue` len ≤ 256 = `BLE_TXQ_SIZE`（78、84）；
  `esp12_enqueue` len ≤ 512 = `ESP12_FRAME_MAX`（375、386）；`Zigbee_Send` len ≤ 64 = `ZIGBEE_USER_MAX`
  （965、979）；`zg_build_zcl` 最大 81B 写入 98B 的 `s_zg.tx`（286-316）；`zg_cmd_send` 有
  `flen > ZG_FRAME_MAX` 拦截（500-505）；`esp12_send_cmd` 的 `snprintf` 目标 132B、源 ≤127+2（297-301）。
- **接收环形缓冲绕圈**：`uart_app.c` 用 `wr_total/rd_total` 单调计数 + `& (SIZE-1)`，
  写超读一整圈时丢最旧并 `overflow++`（485-489），驱动每圈最多读 64B（esp12.c:796、ble.c:263）
  或 4×32B（zigbee.c:828-843），不会因下标绕圈丢帧；UART 溢出有 `Uart_GetOverflow` 可查。
- **ZigBee 解析器上限**：`buf[98]`，写前 `idx >= ZG_FRAME_MAX` 检查（360-367），`len=96` 时
  恰好 `idx=98` 完成一帧，**无越界**；长度字段 2..96 之外的帧直接作废（349-354）。
- **半帧/粘包/乱码/坏校验/非法长度**：自检 5-10 项覆盖（zigbee.c:1191-1259），逻辑与代码一致，
  非“注释说做了”。
- **BLE 清缓冲 while 有轮次上限**：`ble_drop_rx` 最多 64 次（184）。
- **ESP12 无长 while**：读 64B（796）、写 16B（838/970）均为单次；状态机每圈只走一步（1150-1315）。
- **Task 路径无 `HAL_Delay`/`Delay_Ms`**（三文件全查过）；无 `malloc/free`、无递归；无 `%f`/`%.1f`
  （`Ble_SelfTest` 只用 `%u`，`Zigbee_Info` 只用 `%s/%02X/%04X/%u`）。
- **`info`/`state` 返回静态区**：esp12 `s_w.info[96]`、ble `s_info[48]`、zigbee `s_zg.info[96]`，
  无栈上指针（esp12.c:1446-1449、ble.c:306-309、zigbee.c:1001-1015）。
- **`rl_driver_t` 六成员**：三个驱动表均齐全且顺序正确（esp12.c:1608-1617、ble.c:379-388、
  zigbee.c:1278-1287）；`send` 全部走自己的队列，没有绕过；`task` 无阻塞等待（除 P1-6/P1-7 的
  UART 发送耗时）。
- **`+++` 无 CRLF**：只发 3 字节（esp12.c:1114、ble.c:344）；`>` 单字节识别并清行（675-680）。
- **`+IPD` 头必须带 `:`**：`if ((ch == ':') && (s_w.ln_len >= 5U) && memcmp(...))`（631）；
  跨包由行缓冲逐字节累加，len 与数据分两次到达无问题（612-655）；`"0,CONNECT"` 的链路号解析在
  `esp12_leading_link`（499-506）。
- **Timer 语义无混用**：等回应用 `Timer_Timeout`（esp12.c:353/1088/1112/1124/1133、ble.c:143/152/161、
  zigbee.c:772/845），周期动作用 `Timer_Expired`（esp12.c:1255、zigbee.c:528/683/780/802/871）；
  `esp12_wait` 的“超时→重发”“ERROR→重发”两条路径都正确重置 `cmd_sent/tries`（353-362）。
- **发送队列满的行为**：esp12 `false + info("txq full")`（380-384）；ble `false`（78-81）；
  zigbee `false + tx_drop++`（970-974）。行为不同但都不会覆盖/乱序。
- **RadioLink 切换时序**：`FlushRx → 选通 → RST 高 → 定时 → RST 低 → FlushRx → init`
  （radiolink.c:280-338），非阻塞、和 `board_module.c` 的选通/脉宽注释一致；
  切换中第二次 `RadioLink_Select` 返回 false（270-273），不会插队。
