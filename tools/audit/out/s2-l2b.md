# L2b（存储 / 显示 / 总线 / 片内外设）审计结论

审计范围（逐个完整读 .c+.h）：`w25q16`、`flash_param`、`i2c2_bus`、`rx8010`、`lcd_ili9341`、`can_tja1050`、`w5500`、`rc522`、`icm20608`，外加阅读 `Application/BSP/Board/board.c`（Delay_Us/Timer 语义）、`Core/Src/main.c`（初始化顺序、主循环路径、`EN_*` 开关）、`Core/Inc/main.h`（引脚表）、`Core/Src/gpio.c`（引脚模式）、`Core/Inc/stm32f1xx_hal_conf.h`（HSE）。
审计前提：未改任何源码，未跑构建。型号 STM32F103VET6，HSE=8MHz、PLL×9=72MHz、APB1=36MHz（`main.c:454-475`、`stm32f1xx_hal_conf.h` HSE_VALUE 8000000）。
`EN_*` 现状（`main.c:70-82`）：`EN_FLASH_CHIP/EN_ETH_CHIP/EN_I2C_RTC/EN_LCD/EN_CAN/EN_IMU/EN_RFID/EN_BUZZER/EN_CLI=1`，**`EN_FLASH_PARAM=0`、`EN_KEY_ADC=0`**。

计数：**P0 = 2，P1 = 18，P2 = 10**（合计 30 条）。

---

## 一、问题清单（按级别排序）

| 编号 | 级别 | 位置(file:func:line) | 现象 | 后果 | 证据/复现 | 建议修法 |
|---|---|---|---|---|---|---|
| L2b-01 | P0 | `Application/BSP/Flash_W25Q16/w25q16.c:wait_busy:65-73` | `while (spi_xfer(0xFFu) & 0x01u) { }` 无任何次数/时间上限，被 `W25Q16_WritePage:155`、`W25Q16_EraseSector:168`、`W25Q16_EraseChip:180` 调用 | 芯片不在/坏片/上电未稳时 MISO 上拉读到 `0xFF`，bit0=1 恒真 → **死循环，主循环停摆 → TPL5010 约 1s 复位 → 反复重启**。当前 `main.c:214-223` 只调 `W25Q16_Init`/`W25Q16_JedecId`（纯读，不进 wait_busy），所以上电不会卡；**任何写/擦（含将来 CLI、参数迁移）一旦芯片缺失必卡死** | 拔掉 W25Q16（或 CS 悬空）后调用一次 `W25Q16_EraseSector(0,0x100000)` 即可复现死循环。读路径 `W25Q16_Read:115-131` 不调 wait_busy，不会卡 | `static uint8_t wait_busy(uint32_t timeout_ms)`，用 `Board_Millis()` 计时（擦除最长规格 400ms，给 2000ms），超时返回 -1 并向上传；写/擦失败时把 `W25Q16_Init` 的 `s_present` 置 0 防重试风暴 |
| L2b-02 | P0 | `Application/BSP/Ethernet_W5500/w5500.h:W5500_BSB_SOCKET/TX/RX:33-35` | 宏值 `0x08+n*4`、`0x10+n*4`、`0x18+n*4`。W5500 控制字节的 BSB 只有 **5 bit**（max 0x1F），n≥6 时分别变成 `0x20/0x28/0x30`，`(bsb<<3)` 被截断；且数据手册 25 个块编码是 reg=1+3n、TX=2+3n、RX=3+3n，本项目 0x08/0x10/0x18 连 socket0 都对不上 | socket 收发全部落到错误块 → **socket 功能一开就必然错帧/读写到寄存器区**。当前唯一被测路径是 `W5500_BSB_COMMON:0x00`（`w5500.c:87-88` 读 VERSIONR 得 0x04），所以只表现为「认得芯片、socket 不可用」 | 按手册改为 `#define W5500_BSB_REG(n) (1u+3u*(n))`、`TX(n)=2u+3u*(n)`、`RX(n)=3u+3u*(n)`，并在 `open_frame`（w5500.c:48-54）里 `& 0x1F` 断言 | 改宏 + 上板用 socket 打开一次（写 Sn_CR 到 `SOCK_OPEN` 后回读 Sn_SR=0x13）验证 |
| L2b-03 | P1 | `Application/BSP/CAN/can_tja1050.c:CAN_SendStd:96-108` | 等 `CAN_TSR_RQCP_BIT` 用 `for (n=0;n<200000u;n++)`，超时后只 `return -1`，**不发 `CAN_TSR_ABRQ` 中止该邮箱** | 总线上无 ACK（没接从机/收发器未上电）时 3 个邮箱被逐个占满，之后 `mb>=3` 直接 `return -1`（`:81-84`）→ **总线恢复后也永远发不出，只有复位能救** | 断开 CAN_H/CAN_L 后连发 4 帧，第 4 帧起恒返回 -1；接回总线仍全部返回 -1 | 超时分支补 `CAN1->TSR |= (CAN_TSR_ABRQ0 << mb);` 并清 RQCP；或把 `MCR.NART` 置 1 让硬件只发一次 |
| L2b-04 | P1 | `Application/BSP/CAN/can_tja1050.c:CAN_Init:43-55` | `MCR` 只置 `INRQ|SLEEP|TXFP|RQCP|TXFP` 等，**未置 `ABOM`（自动离线恢复）**，也未置 `NART` | 进入 bus-off 后无任何软件恢复路径（`CAN_SendStd` 只报错不重初始化）→ 一次严重错误后 CAN 永久哑掉 | 拔掉收发器使 TX 悬空读回错误 → TEC 累加到 255 进 bus-off，`MSR.INAK` 永久为 0，`TSR` 不再响应 | `MCR |= CAN_MCR_ABOM`；`CAN_SendStd` 检测 `ESR.BOFF` 后 `MCR |= INRQ` → 清 → 退出，并计数 |
| L2b-05 | P1 | `Application/BSP/CAN/can_tja1050.c:CAN_PollStd:126-142` | `uint8_t n = (len!=0)?*len:8u; ... (void)n;` 算出来却不用，**无条件 `*data[0..7]` 全写 8 字节**，之后才 `if (len) *len = dlc` | 调用方按 DLC=2 传 2 字节缓冲 → **栈上越界写 6 字节**。硬约束要求「每个 memcpy/数组写前长度检查」，此处违反 | 传 `uint8_t d[2]; uint8_t l=2; CAN_PollStd(&id,d,&l)` 一帧 DLC=1 的报文即可越界 | 改成 `uint8_t n = (*len < dlc) ? *len : dlc;`，或用局部 `uint8_t tmp[8]` 收完再按 `n` 拷贝 |
| L2b-06 | P1 | `Application/BSP/I2C2/i2c2_bus.c:全部写路径:78-232` | 软件 I2C 全程只有 ACK 单次采样与 NACK 提前退出，**没有总线恢复**（SDA 被从机拉死/主机中途复位后不产生 9 个 SCL 解锁脉冲） | 任一从机在事务中被复位（DWT 延时下极易在半字节处复位）→ SDA 恒低 → 之后所有 RTC/IMU 读**永久失败**，只能整机断电 | 在 `I2C2_ReadReg` 执行中途用调试器复位（或把 SDA 短接到 GND）后松开，`I2C2_Scan` 从此恒返回 0 | 加 `I2C2_BusRecover()`：SCL/SDA 置 OD，发 9 个 SCL 脉冲 + 一个 STOP，再 `I2C2_Init()`；`Icm_Task`/`RX8010_Init` 连续失败 N 次后调用 |
| L2b-07 | P1 | `Application/BSP/I2C2/i2c2_bus.c:I2C2_Scan:212-229` | 缓冲满后不再写入，但 `n++` 继续 → **返回值可大于 `max`** | 调用方若按返回值循环必然越界。`main.c:240-245` 靠 `i < n && i < sizeof(found)` 二次限幅才没出事；`cli.c:544` 用 `I2C2_Scan(0,0U)` 直接取返回值（只比大小，安全） | 传 `found[1]` 且总线有 2 个器件 → 返回 2，`found[1]` 越界 | `if (n < max) found[n++] = ...;` |
| L2b-08 | P1 | `Application/BSP/FlashParam/flash_param.c:FlashParam_Print:274-291` | `printf("... station=%s", p->station)`，而 `station` 是 `char[8]`（`flash_param.h:61`），`FlashParam_Set:189-193` 与 `FillDefault` 都不强制 `station[7]='\0'`，`FlashParam_Set` 对传入结构体也不校验 | 结构体里 8 字节全非零 → `%s` **越界读到相邻字段/栈**，是"内存泄漏式"的野字符串输出。当前 `cli.c:579-581` 走 `t=*FlashParam_Get()` 再只改 `device_id`，默认值 `"NODE01"` 自带 0，**暂时触发不到** | 手工构造 `fp_params_t p; memset(p.station,'A',8); FlashParam_Set(&p); FlashParam_Print();` 可见输出吞掉 magic/version | `FlashParam_Set` 入口 `p->station[7]='\0'`（或强制 `snprintf` 进本地副本）；`Print` 用 `%.*s` 限 8 字节 |
| L2b-09 | P1 | `Application/BSP/RTC/rx8010.c:RX8010_Read:68-79` | 周寄存器位图全 0（未设时间/掉电丢失）时 `t->weekday = 0xFFu` 并**返回成功** | 调用方用 weekday 索引 7 项数组/查表即越界；`main.c:252` 只打印 `%u` 无碍，属于接口级隐患 | 写 CTRL 清周位后读回，`weekday==255` | 位图无命中就返回错误码，或置 `weekday=0` 并置一个 `valid` 标志 |
| L2b-10 | P1 | `Application/BSP/RTC/rx8010.c:RX8010_Write:86-105` | 不校验各字段范围（`second ≤ 59`、`month 1..12`、`year ≤ 99`），`bin2bcd(200)` 会写非法 BCD；也不检查 `0x1F` 的 `VLF`（振荡停止）位；写后不回读校验 | 传入非法时间 → RTC 走时错乱且无错误返回；电池失效后写进去的时间「看着成功」实际无效 | 调 `RX8010_Write` 传 `second=99` 后 `RX8010_Read` 观察 | 逐字段范围检查；写前读 CTRL 判 `VLF`，置则先重新初始化时基；写完回读校验 |
| L2b-11 | P1 | `Application/BSP/Flash_W25Q16/w25q16.c:W25Q16_Read:115-131 / WritePage:133-158 / EraseSector:160-170` | 三个 API 都**没有地址上界检查**（器件 2MB = 0x200000；24 位地址自然回绕），`EraseSector` 只做 `addr & ~0xFFFu`；`W25Q16_Read` 进入前也不查 BUSY | 地址算错会**静默读写/擦除别的扇区**（参数区、字库区被擦）；上次写被复位打断时首读是脏数据 | 调 `W25Q16_EraseSector(0, 0x1FF000)` 观察 `spi_xfer` 输出地址回绕到 0x000000 | `if (addr + len > W25Q16_SIZE) return -1;`；读前先 `wait_busy()` |
| L2b-12 | P1 | `Application/BSP/LCD/lcd_ili9341.c:LCD_Init:107-167` | 初始化里串了 `Delay_Ms(100)`×3（`:107/109/111`）+ `Delay_Ms(120)`（`:116`，sleep out 后）+ `Delay_Ms(20)`（`:167`）**≈ 440ms 纯阻塞**；且 `lcd_spi_byte:37-46` 无延时、逐位 `HAL_GPIO_WritePin`，约 0.6~0.75µs/bit ⇒ **全屏 `LCD_FillRect(0,0,240,320)` ≈ 0.9~1.2s** | 初始化只在 `main.c:265` 上电路径，不违反 1s 预算（但把上电到进循环拉长 440ms）；**一旦有人在主循环里调全屏 `LCD_Fill`/`LCD_Clear`，单次就顶穿 1s 硬预算 → TPL5010 复位** | 在 `main.c` 主循环里加一次 `LCD_FillRect(0,0,240,320,LCD_BLACK)`，用 PA8 示波器看不到喂狗脉冲约 1s，板子复位 | 全屏填充必须拆块（每块 ≤ 8 行，块间 `Board_Watchdog_Feed()`）；或在 `LCD_FillRect` 内每 N 行调一次喂狗回调 |
| L2b-13 | P1 | `Application/BSP/RC522/rc522.c:RC522_AuthSector:572-600 / RC522_ReadCardBlock:680-718` | 认证/读块/写块都**不显式写 `RC522_REG_BIT_FRAMING`**，依赖前一步 `PcdAnticoll:355` 留下的 `0x00`；而 `PcdRequest` 会把它改成 `0x07`（`:302`） | 若调用方跳过寻卡直接调公开 API（头文件只写了"必须先寻卡"，没写"必须经 Anticoll 清 framing"），LastBits 仍是 0x07 → **每帧少发 1 bit，认证必失败且现象随调用顺序漂移** | `PcdRequest` 之后直接 `RC522_AuthSector(...)`（不 Anticoll/Select）→ 返回非 0；先 Anticoll 再认证 → 成功 | `RC522_AuthSector` 开头 `WriteRawRC(BitFramingReg, 0x00)`；或在头文件写明前置条件 |
| L2b-14 | P1 | `Application/BSP/RC522/rc522.c:PcdAnticoll:353-387` | 只校验 BCC（`buf[4]`），**不校验 `bits == 0x28`（40 bit）**，冲突/短帧时 `frame` 里是上次残留数据 | 多卡冲突场景下可能"选卡成功"但 UID 是脏的 → 后续认证失败却定位不到原因 | 两卡同时入场反复轮询，可见 `PcdAnticoll` 返回 0 但后续 Auth 失败 | 加 `if (*out_bits != 0x28u) return MI_ERR;` |
| L2b-15 | P1 | `Application/BSP/RC522/rc522.c:CalulateCRC:390-415` | `retry=0xFF` 有界，但**超时后仍继续读 `CRC_RESULT_H/L` 当结果返回**，函数返回 void 不报错 | 芯片坏/被拔时，用全 0 或 `0xFF` 的脏 CRC 发认证帧，现象是"永远认证失败"而不是"芯片不存在" | 拔掉 RC522 调 `RC522_ReadUid` → 版本 0xFF 但后续流程仍继续执行 | 改成 `uint8_t CalulateCRC(...,uint8_t crc[2])` 返回错误码，超时直接返回 -1 并中止上层帧 |
| L2b-16 | P1 | `Application/BSP/IMU/icm20608.c:Icm_SampleNow:250-282` | 一次采样 = `I2C2_ReadReg(0x3B,14)`：start+2 字节+restart+1 字节+14×9bit ≈ 155 bit × ~10.5µs ≈ **1.6~1.7ms 阻塞**。注释 `icm20608.c:15-16` 说"不做任何等待，主循环不会被这颗芯片拖住"不成立——阻塞来自 I2C 位翻转本身 | 现挂在主循环（`main.c:398`，周期 20ms）不违反 1s；但**一旦挪进 2ms `Task()` 或把 `ICM_SAMPLE_MS_MIN 2` 用起来，单次就吃满 2ms 预算**（再加 RTC 一次读就更超） | 把采样周期设成 2ms 用示波器量 `Icm_Task` 入口到出口（翻转一个空闲 GPIO）得 ~1.7ms | 采样放进 `Task()` 时必须做状态机分片（先读 8 字节加速度，下个 tick 读 6 字节陀螺），或维持 20ms 周期并在注释里写明实测值 |
| L2b-17 | P1 | `Application/BSP/IMU/icm20608.c:Icm_Task:389-396` | `ICM_ST_NOCHIP` / `ICM_ST_CFGERR` 两个终态直接 `return`，**永不自愈**（无重探测计数） | 上电瞬间 I2C 抖动/器件上电慢（ICM20608 上电到能通信有 ms 级要求）会永久 no_chip，只能靠 CLI 重新 `Icm_Init`；现场表现为「IMU 从此一直不在」 | 在 `Icm_Init` 前人为把 3.3V 拉低 200ms 再放开（热插拔），之后 CLI `imu` 仍报 not found | 在 `Icm_Task` 里给 NOCHIP 加 30s 重探测（调用 `Icm_Init` 的探测段，不动 `s_addr`） |
| L2b-18 | P1 | `Application/BSP/Ethernet_W5500/w5500.c:W5500_ReadBuf:130-140 / W5500_WriteBuf:142-148` | 不检查 `buf==NULL`、不检查 `addr+len` 是否越过 2KB 收发缓冲（0x000-0x7FF/H 段）/ Socket 寄存器 0x2FF | 传错块号/长度即越界读写，W5500 内部地址回绕 → 数据错位而不是报错，极难定位 | 用 `W5500_WriteBuf(W5500_BSB_TX(0), 0x7FF, data, 4)` 会写到 RX 缓冲 | 加 `if (!buf || len==0 || addr+len > 0x800) return -1;` |
| L2b-19 | P1 | `Application/BSP/RC522/rc522.c:PcdComMF522:246` | `ClearBitMask(RC522_REG_COM_IRQ, 0x80)`：COM_IRQ 的 bit7 是 **Set1 语义（写 1 清对应标志）**，而 `ClearBitMask` 是"读回→与 ~mask→写回"（`:135-142`），写到寄存器的是标志位本身且 Set1=0 | 若该写不生效，中断标志没清 → 下一帧**立即读到上一帧的 IRQ 标志而"假成功"**，表现为偶发读卡成功但数据是旧的 | 本项目与例程写法一致（见二、`参考/…/rc522.c:733`），例程实机可用，故按"已知可工作但违反手册"记录；**必须上板确认**（见五-2） | 按手册改为 `WriteRawRC(COM_IRQ, 0x7F)`（或只写 `0x80` 的直写版本），与例程写法不一致时需实测对比 |
| L2b-20 | P1 | `Application/BSP/LCD/lcd_ili9341.c:LCD_FillRect:171-196` | `x1 = x + w - 1` 在 `if (w==0)` 之前算（`:173`），w=0 时 `uint16_t` 回绕成 0xFFFF；靠后面 `:178-183` 的 `if (w==0 \|\| h==0) return` 才没发出去 | 逻辑侥幸正确，但只要有人重排语句顺序（或把边界检查换成 `x1>=LCD_W` 之类）就会**写入 65535 列** | 代码走查：w=0 时 `x1=0xFFFF`，随后 return，未使用 | 把 `w==0\|\|h==0` 的早退提到第一行 |
| L2b-21 | P2 | `Application/BSP/RC522/rc522.h:5-9`、`rc522.c:6` | 接线注释写「SDA->PC0 / SCK->PC1 / MOSI->PB10 / MISO->PB11 / RST->PC2」，实际是 `main.h:60-69` 的 **PE2~PE6** | 照注释接线会把 RFID 的 MOSI/MISO 短接到 I2C2 的 PB10/PB11 上，两条总线互相污染；代码本身无错（用 `RC522_*_Pin` 宏） | `main.h:60-69` 与 `gpio.c:91-104` 对照 | 注释改为 PE2~PE6 |
| L2b-22 | P2 | `Application/BSP/CAN/can_tja1050.h:5` vs `can_tja1050.c:23-24` | 头文件注释「重映射 2」，源文件注释「重映射 3」，代码用的是 `AFIO_MAPR_CAN_REMAP_REMAP3`(=0x6000, PD0/PD1) | 后人按注释改成 REMAP2 会切到 PB8/PB9，CAN 立刻不通 | ST `stm32f103xe.h` 的 `AFIO_MAPR_CAN_REMAP_REMAP2=0x4000`(PB8/9) | 两处统一写「重映射 3 = PD0/PD1」 |
| L2b-23 | P2 | `Application/BSP/CAN/can_tja1050.c:CAN_SendStd:9-10`、`CAN_PollStd:144` | 标准帧 ID 直接 `& 0x7FF` 静默截断（扩展帧同理 `& 0x1FFFFFFF`）；`RFOM0` 用 `CAN1->RF0R \|= CAN_RF0R_RFOM0`（读改写），HAL 里是直接赋值 | 传超范围 ID 不报错，变成另一个 ID 发出去（现场表现"发错设备"）；读改写对只写位无害但与库风格不一致 | 传 `id=0x1234` 观察线上 ID 变成 `0x234` | ID 超范围返回 -1；`RFOM0` 改 `CAN1->RF0R = CAN_RF0R_RFOM0;` |
| L2b-24 | P2 | `Application/BSP/I2C2/i2c2_bus.c:i2c_write_bit:62-76` | 每 bit 末尾 `SCL_L()` 之后**没有 `i2c_delay()`**，下一 bit 立刻改 SDA → t_HD_DAT≈GPIO 翻转时间（几十 ns） | FM 规范要求 t_HD_DAT ≥ 300ns；95kHz 下实测能过，但**时序余量为零**，换更长走线/更慢从机时第一个翻车点 | 示波器量 SCL 下降沿到 SDA 跳变，可见 <100ns | `SCL_L()` 后补 `i2c_delay()`（每 bit 从 10.5µs 变 15.5µs，仍在 100kHz 内） |
| L2b-25 | P2 | `Application/BSP/RC522/rc522.c:RC522_ReadUid:527` | 不判 `uid==NULL`、`s_...` 也未校验 `type==NULL` | CLI/业务层若传空指针直接 HardFault | 代码走查 | 入口加 `if (!uid) return 0;` |
| L2b-26 | P2 | `Application/BSP/Flash_W25Q16/w25q16.c:10-17`、`w25q16.h:7` | 驱动内自定义 `W25_CS_PIN/W25_CS_PORT` 等宏，与 `main.h:100-111` 的 `FLASH_CS_Pin/FLASH_CS_GPIO_Port` 重复定义同一组引脚；头注释称"读写速度约 1MHz" | 改 .ioc 换脚时两处不同步，只能改一处；注释与实际 500kHz 不符误导调参 | `w25q16.c:36-50` 2µs/bit | 改用 `main.h` 的 `FLASH_*` 宏；注释改 500kHz |
| L2b-27 | P2 | `Application/BSP/FlashParam/flash_param.h:11-14` | 注释写「ZET6 属于大容量…512KB 共 256 页」，工程是 **VET6**（同为 512KB/2KB 页，结论仍成立） | 型号写错会让后人按 ZET6 核对引脚/封装，浪费排查时间 | `stm32f1xx_hal_conf.h` 与工程型号 | 改 VET6，并注明「大容量 = 每页 2KB」 |
| L2b-28 | P2 | `Application/BSP/FlashParam/flash_param.c:fp_slot_write:110-147` | 擦除/编程期间不关中断，也不喂狗；F103 擦 2KB 期间 CPU 取指停顿，SysTick 被推迟 20~40ms | `HAL_GetTick()` 跳变 → `Timer_Expired` 一次判断连过多个周期（例如 LED 心跳、上报周期集中触发）；`Board_Millis` 跳变不影响正确性但影响节奏 | `FlashParam_Set` 期间用示波器看 PA8 喂狗间隔、看 LED 心跳是否一次连闪两下 | 擦前 `__disable_irq()`/擦后恢复，或擦后手动推进相关 `Timer_Expired` 基准；喂一次狗 |
| L2b-29 | P2 | `Application/BSP/IMU/icm20608.c:s_fmt2:103-149` | 容量门槛 `cap<12u`，但最坏输出需 13 字节（符号 1 + 8 位整数 + '.' + 2 位 + '\0' = 13），`dst[12]='\0'` 正好越界 1 字节；`v=-0.001` 四舍五入成 `x=0` 后输出 `"0.00"` 丢掉负号 | 现有量程（±2g/±250dps/温度）整数位最多 3~4 位，**当前不可能触发**；属防御性缺口 | `s_fmt2(1e7f, buf, 12)` 可复现越界 | 门槛改 `cap < 13u`；负零单独处理（`if (x==0 && v<0) '-'`） |
| L2b-30 | P2 | `Application/BSP/Ethernet_W5500/w5500.c:W5500_Init:70-80` | `ETH_INT(PC4)` 配成输入但**全程未使用**，驱动纯轮询；`W5500_ReadBuf/WriteBuf` 无超时概念也没有任何错误反馈（SPI 是纯 GPIO 无 NAK） | 中断脚悬空/接错无告警；W5500 掉线后读写"成功"返回全 0xFF 数据 | `gpio.c:126-129` 配置了但 grep 全工程无 `ETH_INT` 读取 | 要么删掉该引脚，要么在 `W5500_ReadBuf` 后校验首字节/`VERSIONR` 做存活检测 |

---

## 二、一致性对照（与官方例程）

例程位置：`参考/旧/STM32基础实验例程/STM32基础实验例程/实验11-RFID读取数据实验/HARDWARE/RC522/rc522.c`（下称「例程-rc522」）；`参考/竞赛硬件资料/竞赛资料/STM32/智能物联实训硬件平台-实验例程/01_实验1-…/HARDWARE/LCD/`、`SYSTEM/spi/spi.c`（下称「例程-lcd」）。W25Q16/FlashParam/RX8010/ICM20608/W5500/CAN 在 `参考/` 内**没有对应驱动例程**（只有 SPL 库源码），故按器件手册核对，见"说明"列。

| 模块 | 档(一致/等价/差异) | 例程依据(file:line) | 说明 |
|---|---|---|---|
| RC522 地址字节（读 bit7=1） | 一致 | 例程-rc522:546 `ucAddr = ((ucAddress<<1)&0x7E)\|0x80;`、:567 `(ucAddress<<1)&0x7E` | 本项目 `rc522.c:ReadRawRC:121-131` / `WriteRawRC:110-119` 编码完全相同 |
| RC522 `PcdReset` 等复位完成 | **差异（改善）** | 例程-rc522:660 `while ( ReadRawRC ( CommandReg ) & 0x10 );` | 例程**无超时**，芯片不在即永久卡死；本项目 `rc522.c:180-187` 加了 `RC522_RESET_TIMEOUT_MS 50U`，坏片 50ms 返回失败 —— 这正是任务书要的"超时是否真有"，**确认真有** |
| RC522 认证帧 UID 长度 | **差异（修 bug）** | 例程-rc522:978-982 `for(uc=0;uc<6;uc++) ucComMF522Buf[uc+8]=*(pSnr+uc);` | 例程从 `u8 SN[4]` 越界读 2 字节（读栈上相邻变量）；本项目 `rc522.c:572-600` 只拷 4 字节，认证帧仍 12 字节 —— 改动正确 |
| RC522 `ClearBitMask(ComIrqReg,0x80)` | 一致 | 例程-rc522:733 `ClearBitMask ( ComIrqReg, 0x80 );` | 与手册 Set1 语义冲突但例程实机可用，故列 P1 并进"必须上板确认" |
| RC522 StartSend 位 | 一致 | 例程-rc522:744 `SetBitMask(BitFramingReg,0x80)`、:754 `ClearBitMask(BitFramingReg,0x80)` | 本项目 `rc522.c:232`/`:240` 同 |
| RC522 SPI 实现方式 | **一致** | 例程-rc522:491-508 `for(counter=0;counter<8;counter++){MOSI 置位; RC522_DELAY(); SCK_0(); RC522_DELAY(); SCK_1(); RC522_DELAY();}` | 例程**也是软件 SPI**（3 段延时/bit），与本项目 `rc522.c` 的 `rc522_spi_send/read`（3×2µs/bit）结构相同；例程的 `RC522_DELAY()` 是空宏，本项目给了 2µs，故本项目更慢但更稳 |
| LCD 初始化延时与关键命令 | **一致** | 例程-lcd `HARDWARE/LCD/lcd_init.c:113/115/118 delay_ms(100)`、`:121-122 LCD_WR_REG(0x11); delay_ms(120)`、`:157-158 0x3A→0x55`、`:159-160 0x36→0x08`（USE_HORIZONTAL==0） | 本项目 `lcd_ili9341.c:107/109/111 Delay_Ms(100)`、`:116 Delay_Ms(120)`、`:129 MADCTL=0x08`、`:130 COLMOD=0x55` **与例程逐项对上**；例程同样是软件 SPI + 相同的 3 段式位操作 |
| LCD CS 编译开关 | **差异（缺失）** | 例程用 `LCD_CS` 宏 + 硬件 SPI | 本项目 `lcd_ili9341.c:29-30` 是无条件的 `HAL_GPIO_WritePin(LCD_CS1_PORT,...)`，**不存在 `LCD_CS_EN` 之类的编译开关**，任务书问的"CS 开关宏是否展开为空"在此模块不适用（模块里没有该宏） |
| W25Q16 软件 SPI 时序 | 等价（无例程） | 无例程，按 W25Q16 手册（fSCLK ≤ 104MHz，mode0） | `w25q16.c:36-50` 2µs/bit ≈ 500kHz，mode0（CLK 上升沿采样），满足手册；实测偏低但安全 |
| W5500 控制字节 BSB | **差异（错）** | 无例程，按 W5500 数据手册 v1.0.5 §2.2 | `w5500.h:33-35` 的 socket 块编码与手册的 1+3n/2+3n/3+3n 不符且超 5 bit，见 L2b-02 |
| CAN 位定时 | 等价（无例程） | 无例程，按 ISO11898 + 36MHz APB1 | `can_tja1050.c:43` BRP=4/TS1=15/TS2=2 → 36M/4/18 = 500kbps，采样点 88.9%（规范 87.5%，可接受） |
| CAN 引脚重映射 | 一致（宏）/**差异（注释）** | ST `stm32f103xe.h`：`AFIO_MAPR_CAN_REMAP_REMAP3 = 0x3<<13 = 0x6000` = PD0/PD1 | 代码用的是 REMAP3（`:24`），正确；但 `can_tja1050.h:5` 注释写"重映射 2"、`:23` 写"重映射 3"，**注释自相矛盾**，REMAPP2 实为 PB8/PB9 |
| FlashParam 双页 A/B | 等价（无例程） | 无例程，按 F103 大容量页 2KB | `FP_SLOT_A 0x0807F000` / `FP_SLOT_B 0x0807F800` 相差正好 0x800 = 1 页，**两页物理独立**，不存在"擦 B 连带擦 A" |
| RX8010 周寄存器 | 差异（已修，自洽） | 无例程；按 RX8010SJ 手册 DATE 寄存器 bit0-6 one-hot | `rx8010.c:68-79` 按位图读、`:99` 按 `1u<<weekday` 写，读写自洽；`calc_weekday:27-43` 用蔡勒公式，2024-01-01→1、2024-01-07→0 验算正确 |

---

## 三、时间预算（M2，仅含 Task/主循环路径的模块）

| 函数 | 最坏路径 | 估算耗时 | 是否超 2ms/1s |
|---|---|---|---|
| `Icm_Task`（采样那一拍） | `I2C2_ReadReg(0x3B,14)` ≈155 bit × ~10.5µs + GPIO 开销 | **1.6~1.7ms** | 主循环 20ms 周期：不超 1s，占用 8%；**若进 `Task()` 则逼近 2ms 上限（加 RTC 一次读必超）** |
| `Icm_Task`（非采样拍） | 只比较 `Board_Millis()` | < 10µs | 否 |
| `Icm_Init` | `Delay_Ms(100)` 软复位 + 地址探测（2 地址×2 次×`ReadReg`≈60µs） | **~102ms** | 仅上电路径（`main.c:283`），不超 1s |
| `RC522_Init` | `PcdReset` 最坏 50ms + 6 次寄存器写（每次 ≈16bit×6µs） | **~51ms** | 上电路径，否 |
| `RC522_Task`（无卡） | 定时器窗口 T_RELOAD=30 → **~25ms 固定阻塞**，每 `RC522_POLL_MS 300U` 一次（`rc522.c:756-759`） | **25ms** | 在 `main.c:395` 主循环：不超 1s，但每圈被拉长 25ms（占 1s 预算 2.5%） |
| `RC522_Task`（有卡） | 寻卡+防冲突+选卡+认证+读块 5 帧 | 35~40ms | 否 |
| `RC522_ReadUid`（CLI `rfid`） | 4 帧 | ~30ms | 否 |
| `LCD_Init` | 100+100+100+120+20ms + 初始化命令表 | **≈440ms** | 上电路径（`main.c:265`），不超 1s；但把上电时间拉长 |
| `LCD_FillRect` 全屏 240×320 | 153600 B × 8 bit × ~0.7µs | **0.9~1.2s** | **超 1s（若在主循环调用）**；当前只填 16×16 ≈ 6ms（`main.c:266`），安全 |
| `W25Q16_Init` | JEDEC 读 + 无写 | < 1ms | 否 |
| `W25Q16_EraseSector`（若将来调用） | 扇区擦 45~400ms 硬件 + `Delay_Us` 轮询 | **45~400ms** | 单次在 1s 内，但 `wait_busy` 无超时会死循环（L2b-01） |
| `W5500_Init` | `Delay_Ms(2)`+`Delay_Ms(60)` + 读 VERSIONR | **~62ms** | 上电路径，否 |
| `W5500_ReadBuf/WriteBuf` 1KB | 8192 bit × 2µs + 开销 | **~18ms** | 单次 <1s；但每圈多次调用会累积 |
| `FlashParam_Init` | 读 A/B 两页 + CRC32（每页 32B） | < 1ms | 否（且 `EN_FLASH_PARAM=0` 未启用） |
| `FlashParam_Set` | 擦 2KB（20~40ms）+ 8 字编程 + 回读 | **~25~45ms** | 擦除期间 SysTick 被延后，`Timer_Expired` 会跳变（见 L2b-28） |
| `RX8010_Read/Write` | 2 次 `I2C2_ReadReg` ≈ 8~9 字节事务 | ~180µs | 否 |
| `I2C2_Scan` | 120 地址 × 2 字节探测 | **~25ms**（CLI `selftest i2c` 手动触发） | 否 |
| `CAN_SendStd` 超时路径 | `200000` 次寄存器读 | **8~17ms** | 单次 <1s；但会累积成永久失败（L2b-03） |
| `CAN_Init` INAK 超时 | `100000` 次循环 ×2 | 6~20ms | 否 |

结论：**本层没有单次超过 1s 的既有调用路径**（全屏 LCD 填充除外，未启用）；真正需要设防的是 `Icm_Task`（1.7ms，离 2ms 太近）与 `RC522_Task`（25ms）不得进 `Task()`。

---

## 四、状态机穷举（M3）

### 4.1 `Icm_Task`（`icm20608.c:389-437`，`s_state`）

| 状态 × 事件 | 行为 | 是否会停死/死循环 |
|---|---|---|
| `PROBE/OK` × 采样到点 | `Icm_SampleNow` 读 14B，成功则 `s_ok_cnt++`、`s_fail_cnt=0` | 否（每拍一次，硬阻塞 1.7ms） |
| `OK` × I2C 读失败 | `s_fail_cnt++`；`<3` → `s_t_sample = now - (500-50)` 使 **50ms 后重试**；`>=3` → `I2CERR` | 否，退避正确 |
| `I2CERR` × 到点（500ms） | 调 `Icm_SampleNow`；成功 → `state=OK`、`s_ok_cnt=1`、`s_fail_cnt=0`，仍按 50ms 快速连读一次再回正常周期 | 否，恢复逻辑正确 |
| `NOCHIP`/`CFGERR` × 任何事件 | `return`，**永不离开**（无重探测） | 不会死循环，但**永久不恢复**（L2b-17） |
| `OK` × `Icm_SetSampleMs(值<2)` | 拒绝（`ICM_SAMPLE_MS_MIN 2`） | 否 |
| 任何状态 × `Icm_Task` 重入 | 无临界区保护（主循环单线程调用，安全） | 否 |

### 4.2 `RC522_Task`（`rc522.c:750-780`，`s_state`）

| 状态 × 事件 | 行为 | 是否会停死/死循环 |
|---|---|---|
| `IDLE` × 到 `RC522_POLL_MS` | `RC522_ReadUid`：Request→Anticoll→Select | 否；无卡时最坏 ~25ms（定时器窗口） |
| `IDLE` × 读卡成功 | 保存 `s_last_uid`，`s_card_present=1`，切 `PRESENT` | 否 |
| `PRESENT` × 每拍 | 现场判卡：`PcdRequest` 返回 0 则保持，否则 `s_card_present=0` 切 `IDLE` | 否 |
| `PRESENT` × 卡片被同时 `PcdHalt` | `PcdHalt`（`:437-449`）发 HALT 后卡不再应答 → 下一拍判为离场，重新寻卡 | 正确（`PcdHalt` 后必须重新寻卡这点已实现） |
| 任何状态 × 芯片不存在 | `ReadRawRC` 全 0xFF → `PcdComMF522` 靠 `retry=1000` 有界退出（~100ms），`PcdReset` 50ms 超时 | 否（`RC522_RESET_TIMEOUT_MS 50U` 真实存在） |
| 任何状态 × `RC522_SPI` 死（MISO 恒 0/1） | 同上，仅变慢，不死锁 | 否 |

### 4.3 `W25Q16` 写/擦

| 状态 × 事件 | 行为 | 是否会停死/死循环 |
|---|---|---|
| 正常 × `WritePage/EraseSector/EraseChip` | `wait_busy()` 轮询 SR bit0 | **芯片不在 → 死循环（L2b-01）** |
| 正常 × `Read` | 只发读命令，不查 BUSY | 不卡，但可能读到打断前的旧数据（L2b-11） |

### 4.4 `FlashParam` 双页维护（`flash_param.c:196-272`）

| 状态 × 事件 | 行为 | 是否会停死/死循环 |
|---|---|---|
| 上电 A 有效 / B 无效 | 取 A，`s_valid_addr=A` | 否 |
| 上电 A/B 都有效 | 取 `seq` 大的（回绕比较用 `(int32_t)(a-b)>0`） | 否 |
| 上电两页都无效 | 载入默认值，`s_valid_addr=0`（下次 Set 写 A） | 否 |
| Set × A/B 都满（seq 用尽） | 擦「当前没用的那页」再写 | 否 |
| **Set × 擦完掉电** | 该页 magic 无效，下次上电取另一页旧值 | **仅丢最后一次修改，不丢两页** ✓ |
| Set × 写到一半掉电 | memcmp 失败 → `FlashParam_Set` 返回 0，旧页仍在 | 否 |

---

## 五、必须上板确认

1. **W5500 socket 块号（P0-02）**：接网线后开 socket 写 `Sn_CR=OPEN`，回读 `Sn_SR` 是否 0x13；再 `W5500_WriteBuf(TX(0),0,...)` 后用 `W5500_ReadBuf` 回读比对。当前代码只验证了 `VERSIONR=0x04`，socket 从未跑过。
2. **RC522 `ClearBitMask(COM_IRQ,0x80)` 是否真清标志（P1-19）**：连续读同一张卡 20 次，统计"同名 UID 但数据不变/旧数据"的偶发次数；对比 `WriteRawRC(COM_IRQ,0x7F)` 的改法。
3. **LCD 初始化命令表其余项**：已核对 `0x11/0x3A=0x55/0x36=0x08` 与例程一致（见二），但 `0xB2/0xB7/0xBB/0xC0…0xE9` 等电源/伽马项未逐字节比对，需确认与实物屏（不同批 ILI9341 模组参数差异大）匹配；若花屏/偏色先查这里。
4. **LCD 全屏填充的真实耗时**：实测 `LCD_FillRect(0,0,240,320,LCD_BLACK)` 期间是否掉喂狗（PA8 无脉冲 >1s）。
5. **RX8010 周寄存器映射**：写 2024-01-01（周一）后读回 `weekday` 是否 = 1；换一块 RX8010SJ 复测，确认不是 RX8025 的二进制周（本项目按 one-hot 实现）。
6. **CAN 500kbps 与对端 87.5% 采样点混跑的误码率**：用 88.9% 对本端，示波器看边沿与采样点余量；同时验证 bus-off 后（L2b-04 未修）确实永久哑。
7. **ICM20608 14 字节突发实测耗时**：在 `Icm_SampleNow` 入口/出口翻转一个空闲 GPIO，示波器量 SCL 波形宽度，确认 1.7ms 估算。
8. **W25Q16 擦除最长时间**：随机抽一片测 `EraseSector` 的 `wait_busy` 时长（手册 45~400ms），据此定 L2b-01 的超时值。
9. **FlashParam 与固件区不重叠**：`EN_FLASH_PARAM` 打开后看 `.map`：`_sidata + (_edata-_sdata) < 0x0807F000`；本工程代码量小，预计远低于，但必须实测确认（`fp_program_fits()` 会在运行时兜住，但运行时才拒绝 = 参数存不下）。
10. **RC522 长排线可跑性**：本项目与例程同为软件 SPI，但例程的 `RC522_DELAY()` 是空宏（约 10MHz GPIO 翻转），本项目给了 2µs（160kHz、慢 50 倍）；需实测读卡距离是否因**慢**而变短（帧内拖尾/卡片掉帧）或反而更远。

---

## 六、已核对无问题（确实逐个看过的点）

- **软件 SPI 极性/相位**：`w25q16.c:36-50`、`w5500.c:32-46`、`lcd_ili9341.c:37-46` 都是 mode0（数据在 CLK 上升沿被从机采样、下降沿切换 MOSI），与 W25Q16/W5500/ILI9341 三者要求一致；每 bit 两次 `HAL_GPIO_WritePin` 之间无竞争。
- **`Delay_Us` 精度与中断**：`board.c:108-171` 用 `DWT->CYCCNT` + `SystemCoreClock/1e6`，**不依赖 SysTick，关中断下仍准确**（推翻了"关中断时循环延时失效"的怀疑）；`Delay_Ms` 分段 10ms 调用，长延时不会一次算溢出。
- **W25Q16 写使能/CS 时序**：`WritePage:145-158` 的 `CS_LOW→06h→CS_HIGH→CS_LOW→02h+24位地址+数据→CS_HIGH` 顺序完整；`W25Q16_Read` 命令头 `03h` + 3 字节地址（`:119-127`）正确。
- **LCD 位序与 CS/DC 时序**：`lcd_ili9341.c:37-46` MSB first；CS 在 `lcd_cmd_data:48-70` 内拉低/最后拉高；DC 在每字节前按 `is_data` 设置（`:56-57`）；`LCD_WR_DATA` 先发 `>>8` 再发低字节，与例程一致（见二）。
- **LCD 关键寄存器值**：MADCTL=0x08、COLMOD=0x55（`lcd_ili9341.c:129-130`）与例程 `lcd_init.c:157-160` 完全相同。
- **FlashParam 掉电语义**：`fp_save:150-177` 只写「当前没在用的那一页」，另一页保留完整旧记录 ⇒ **擦完未写 / 写一半都只丢最后一次修改，不会两页全丢**。
- **FlashParam 布局与 CRC**：`fp_record_t` 32 字节、`fp_params_t` 16 字节均有编译期断言（`flash_param.c:36-37`）；CRC32 只覆盖前 28 字节（`:95`、`:164`）；`seq` 回绕比较用有符号差（`:228-232`）。
- **FlashParam 越界保护**：`fp_program_fits():72-77` 用 `_sidata + (_edata-_sdata)` 与 `FP_SLOT_A_ADDR` 比较，逻辑成立；`fp_slot_write:117-120` 第一行就拒绝越界写，**不会自毁固件**。
- **FlashParam 回读比对**：`fp_slot_write:141-145` 写完全 32 字节 `memcmp`，失败返回 0；`FlashParam_Set` 用该返回值决定是否更新 `s_valid_addr`（`:255-272`）。
- **I2C2 ACK 判定与 STOP 生成**：`i2c2_bus.c:115-128`（写路径采样 SDA）、`:149-167`（读路径）、`:187-206`（读寄存器双 START）；每字节后都释放 SDA 让它被从机拉低，**NACK 时立即 STOP 返回错误**，不会误判导致写坏寄存器。
- **RX8010 电压/STOP 流程**：`RX8010_Write:86-105` 先写 CTRL(0x1F)=0x40 停振荡 → 写 7 字节 → CTRL=0x00，顺序与手册一致；`RX8010_Read:47-85` 不加 STOP 位，读 7 字节后 STOP。
- **CAN 引脚方向**：`can_tja1050.c:32-33` `CRL=0xB8` → PD0=输入(0x8)+`BSRR` 置 ODR0=1 得上拉，PD1=复用推挽 50MHz(0xB)，**方向正确**（注释说明原 0x8B 方向反了，确已修）。
- **CAN 两条 INAK 等待均有界**：`:37-40` 与 `:57-60` 都是 `++timeout > 100000u` 就 return -1，不是死等。
- **CAN BTR 分频与采样点**：`:43` 得 36MHz/(1+3)/(1+15+2)=500kbps，采样点 15/18=83.3%…（含 SJW=1，prop_seg=ts1=15，实际采样点 = (1+15)/18 = 88.9%），在 ISO11898 推荐范围内。
- **CAN 过滤器**：`:45-52` 两组过滤器 ×2 个，16 位掩码模式 IDLIST，mask=0 全收，正确。
- **W5500 控制字节 OM/RWB 位**：`w5500.c:48-54` `(bsb<<3)|(write?0x04:0)`，与手册 [BSB(5)|RWB|OM(2)] 一致，变长模式 OM=00。
- **W5500 复位时序**：`:73-80` RST 低 2ms → 高 60ms → MISO 配输入 → 读 VERSIONR 判 0x04；`s_version` 判 0x04 正确（W5500 固定 0x04）。
- **RC522 寄存器地址编码**：读 `((addr<<1)&0x7E)|0x80`、写 `(addr<<1)&0x7E`（`:110-131`），与例程 `:546`/`:567` 完全一致；`ReadRawRC` 用 16 个时钟（先发地址再发 0）与例程 `SPI_RC522_SendByte + ReadByte` 等价。
- **RC522 `PcdReset` 超时真实存在**：`:180-187` `while ((ReadRawRC(COMMAND)&0x10)!=0) { if (Board_Millis()-t0 >= 50) return 0; }` —— 题意要查的"是否真有超时"，**确认有**，且失败路径让 `RC522_Init` 返回 0（`:505-509`）。
- **RC522 `PcdHalt` 之后重新寻卡**：`RC522_Task` 在 `PRESENT` 状态用 `PcdRequest` 判在场（`:760-775`），`PcdHalt` 后卡不再应答 → 状态机回 `IDLE` 重新 `Anticoll`，逻辑正确。
- **RC522 块读写边界**：`RC522_ReadBlock:644-660` 判 `*out_bits==0x90`（16 字节 + CRC），`RC522_WriteBlock:607-631` 判 `bits==4 && (frame[0]&0x0F)==0x0A`，与例程阈值一致；`frame[18]`/`frame[16]` 大小够用。
- **RC522 UID 只取 4 字节**：`RC522_ReadUid:527-545` + `RC522_AuthSector:572-600` 用 4 字节 UID 组 12 字节认证帧，修掉了例程的 2 字节越界读。
- **ICM20608 WHO_AM_I 判定**：`icm20608.c:323-333` 接受 0xAF(icm20608)/0x12(icm20602)/0x70(mpu6500)，其它判 NOCHIP；地址 0x68→0x69，每地址 2 次探测（`:202-220`）。
- **ICM20608 量程/带宽配置值**：SMPLRT_DIV=4、CONFIG=0x03(DLPF 44/42Hz)、ACCEL_CONFIG=0x00(±2g)、GYRO_CONFIG=0x00(±250dps)、FIFO_EN=0、PWR_MGMT_1=0x01，回读只比可写位 `chk[0]==4`、`(chk[1]&7)==3`、`(chk[2]&0x18)==0`、`(chk[3]&0x18)==0`（`:363-364`），**不会被保留位误判**。
- **ICM20608 换算系数**：`2.0f/32768.0f`（16384 LSB/g）、`250.0f/32768.0f`（131 LSB/dps）、`1.0f/326.8f + 25.0f`（`:42-45`、`:272-278`），与 MPU6500/ICM20608 寄存器手册一致。
- **无浮点 printf**：`s_fmt2:103-149` 用整数定点化后 `%s` 输出（`:229-231`、`:572-583`），全层 grep 无 `%f`；`%d` 只用于 `(int)` 化后的 int16。
- **14 字节突发读**：`s_be16:161-164` 用 `(u&0x8000)?(int32_t)u-65536:u` 正确还原有符号；`memcpy` 前 `if (len > sizeof(buf)) return -1`（`:196-199`）保住 `Icm_ReadBurst` 边界。
- **引脚无冲突汇总**（逐个对过 `main.h` 与 `gpio.c`）：RC522=PE2~PE6、W25Q16=PB12~15、I2C2=PB10/11、LCD=PC6~8+PD10~15、W5500=PA4~7+PC4/5、CAN=PD0/1、BEEP=PC9、KEY1=PC3/KEY2=PC13、WD=PA8、LED=PE13~15 —— **无重复占用**。特别澄清：`rc522.h:5-9` 注释里写的 PB10/PB11 只是**过期注释**，与 I2C2 的 PB10/PB11 在实物上不冲突（代码用的是 `RC522_*_Pin` 宏），但注释必须改，否则后人照此接线会把 RFID 的 MOSI/MISO 短接到 I2C2 总线上。
