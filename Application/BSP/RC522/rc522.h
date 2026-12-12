/**
  * RC522 读卡模块驱动（MFRC522 + 软件 SPI）
  *
  * ================== 接线（任务书方案，2026-12-10 定）==================
  *   SDA(CS) -> PC0      片选，低有效；由软件控制，**不能接地**
  *   SCK     -> PC1      时钟，空闲低电平
  *   MOSI    -> PB10     主 -> 从
  *   MISO    -> PB11     从 -> 主（输入上拉）
  *   RST     -> PC2      复位，低有效；空闲高
  *   GND     -> GND      ⚠ 必须与 MCU 共地
  *   3.3V    -> 3.3V     ⚠ MFRC522 上限 3.6V，接 5V 会烧
  *   IRQ     -> 不接      本驱动用轮询，不用中断
  *
  * ================== 为什么是软件 SPI ==================
  *   STM32F103ZET6 三条硬件 SPI 都不给用：
  *     SPI1(PA5/PA6/PA7) 被 KEY2/3/4 占用
  *     SPI2(PB13/14/15)  预留给 LCD
  *     SPI3(PB3/PB4/PB5) 需关 JTAG 才能用，重映射脚 PC10/PC11 又被 485 串口占
  *   所以这 5 根脚由软件一位一位翻转。速度约 160kHz，
  *   读一次 UID 只要几毫秒——RC522 上限 10MHz，但我们根本不需要。
  *
  * ================== 引脚配置从哪来 ==================
  *   模式/上下拉/时钟使能全部由 CubeMX 生成的 MX_GPIO_Init() 负责
  *   （.ioc 里已把 PC0/PC1/PC2/PB10 配成推挽输出、PB11 配成上拉输入）。
  *   本模块只负责读写电平，不自己配 GPIO——符合项目「外设从 .ioc 加」的规矩。
  *   代价：必须先在 CubeMX 里 Generate Code，否则下面的引脚宏不存在，
  *   编译会直接被 #error 拦住（比在硬件上瞎猜好）。
  */
#ifndef __RC522_H
#define __RC522_H

#include <stdint.h>
#include "main.h"      /* 生成代码在这里提供 RC522_xxx_Pin / RC522_xxx_GPIO_Port */

/* ==================== 现场配置 ==================== */

/* 1 = 打 [RFID] 日志；0 = 静音（只保留接口，不打印） */
#define RC522_LOG_EN        1

/* 轮询间隔（毫秒）。300ms 是手感与 CPU 占用的折中：
   再快没意义（人放卡没那么快），再慢会觉得"刷了没反应" */
#define RC522_POLL_MS       300U

/* 软件 SPI 半周期延时（微秒）。2us -> 约 160kHz。
   杜邦线长、或读卡不稳时可加大到 5，宁可慢也别错 */
#define RC522_SPI_DELAY_US  2U

/* RC522 FIFO 深度，也是单次收发的最大字节数 */
#define RC522_FIFO_LEN      64U

/* ==================== MFRC522 寄存器（只列用到的） ==================== */
#define RC522_REG_COMMAND       0x01
#define RC522_REG_COM_IEN       0x02
#define RC522_REG_COM_IRQ       0x04
#define RC522_REG_DIV_IRQ       0x05
#define RC522_REG_ERROR         0x06
#define RC522_REG_STATUS2       0x08
#define RC522_REG_FIFO_DATA     0x09
#define RC522_REG_FIFO_LEVEL    0x0A
#define RC522_REG_CONTROL       0x0C
#define RC522_REG_BIT_FRAMING   0x0D
#define RC522_REG_COLL          0x0E
#define RC522_REG_MODE          0x11
#define RC522_REG_TX_CONTROL    0x14
#define RC522_REG_TX_AUTO       0x15
#define RC522_REG_RX_SEL        0x17
#define RC522_REG_RF_CFG        0x26
#define RC522_REG_T_MODE        0x2A
#define RC522_REG_T_PRESCALER   0x2B
#define RC522_REG_T_RELOAD_H    0x2C
#define RC522_REG_T_RELOAD_L    0x2D
#define RC522_REG_CRC_RESULT_L  0x22
#define RC522_REG_CRC_RESULT_M  0x21
#define RC522_REG_VERSION       0x37

/* ==================== MFRC522 命令字 ==================== */
#define RC522_CMD_IDLE          0x00
#define RC522_CMD_AUTHENT       0x0E
#define RC522_CMD_TRANSCEIVE    0x0C
#define RC522_CMD_RESETPHASE    0x0F
#define RC522_CMD_CALCCRC       0x03

/* ==================== 卡片命令字 ==================== */
#define RC522_PICC_REQIDL       0x26   /* 寻天线区内未休眠的卡 */
#define RC522_PICC_REQALL       0x52   /* 寻天线区内所有卡；也能唤醒 HALT 态的卡 */
#define RC522_PICC_AUTH_A       0x60   /* 验证 KEY A（例程 PcdAuthState 的 0x60 模式） */
#define RC522_PICC_READ         0x30   /* 读块（例程 PcdRead 的命令字） */
#define RC522_PICC_WRITE        0xA0   /* 写块（例程 PcdWrite 的命令字） */

/* ==================== 返回状态 ==================== */
#define RC522_OK                0
#define RC522_NOTAGERR          1
#define RC522_ERR               2

/**
  * 函    数：初始化 RC522
  * 参    数：无
  * 返 回 值：1 = 芯片应答正常（版本寄存器读到了合理值）
  *           0 = 读不到芯片（SPI 接线错 / 没供电 / 没 Generate Code）
  * 注    意：必须在 MX_GPIO_Init() 之后调用。内部有超时保护，
  *           SPI 不通时不会死等（原例程的 while 死循环会卡住开机）。
  */
uint8_t RC522_Init(void);

/**
  * 函    数：读芯片版本寄存器（诊断用）
  * 参    数：无
  * 返 回 值：VersionReg 的值。正常是 0x91/0x92，
  *           读成 0x00 或 0xFF 基本就是接线/供电问题
  * 注    意：单独暴露出来，是为了让你在"读不到卡"时
  *           先分清是"芯片没通"还是"卡没感应到"。
  */
uint8_t RC522_ReadVersion(void);

/**
  * 函    数：寻卡并读出一张卡的 UID
  * 参    数：uid      输出，4 字节卡号
  *           tag_type 输出，2 字节卡类型（0x0400=M1 S50，可传 NULL 不看）
  * 返 回 值：1 = 成功读到卡；0 = 天线区没有卡或通信失败
  * 注    意：一次调用完成 寻卡 -> 防冲突 -> 选卡 -> 发 HALT 四步。
  *           **最后那步 HALT 是关键**：ISO14443A 的卡被选中后进入 ACTIVE 态，
  *           不再应答寻卡命令，不 HALT 就会出现"读到一次 -> 报 card removed ->
  *           又读到"的交替现象（2026-12-10 实机遇到的就是这个）。
  *           HALT 后卡退回休眠，下一次 RC522_PICC_REQALL(0x52) 正好能唤醒它。
  *           非阻塞，主循环里调，不要在中断里调（内部有微秒级忙等）。
  */
uint8_t RC522_ReadUid(uint8_t uid[4], uint16_t *tag_type);

/**
  * 函    数：验证 M1 卡指定块的 KEY A 密码
  * 参    数：block 块地址 0~63（M1 每扇区 4 块，绝对块号 0~63）
  *           key   6 字节密钥；出厂白卡都是 6 个 0xFF（例程的 KEY_A）
  *           uid   卡片 UID，取前 4 字节即可（M1 认证帧里的卡号就是 4 字节，
  *                 直接把 RC522_ReadUid 的 uid[4] 传进来；传 6 字节数组也行）
  * 返 回 值：0 = 验证成功；非 0 = 失败（RC522_ERR）
  * 注    意：对齐例程 …/RC522/HARDWARE/rc522.c:966-1002 的 PcdAuthState。
  *           发 0x60 + 块号 + 6 字节密钥 + 4 字节 UID 共 12 字节给 PCD_AUTHENT，
  *           收发成功后还要看 Status2Reg(0x08) 的 bit3（MFCrypto1On）是否置位，
  *           与例程的判定方式完全一致。
  *           ⚠ 调用前卡片必须处于「已选卡（ACTIVE）」状态，也就是必须在
  *           寻卡 -> 防冲突 -> 选卡 之后紧接着调。本文件的 RC522_ReadUid
  *           返回前已经 PcdHalt()，卡片回到 HALT 态，直接接着调本函数必然失败。
  */
uint8_t RC522_AuthSector(uint8_t block, const uint8_t key[6], const uint8_t uid[4]);

/**
  * 函    数：读 M1 卡一块（16 字节）
  * 参    数：block 块地址 0~63
  *           buf   输出，16 字节数据
  * 返 回 值：0 = 成功；非 0 = 失败（RC522_ERR）
  * 注    意：对齐例程 …/RC522/HARDWARE/rc522.c:1047-1077 的 PcdRead。
  *           发 0x30 + 块号 + 2 字节 CRC；例程用「返回位数 == 0x90」判成功
  *           （0x90 = 144 bit = 16 字节数据 + 2 字节 CRC），这里照抄，
  *           CRC 内容本身不校验（例程也没校验）。
  *           ⚠ 读之前必须先通过 RC522_AuthSector 认证，否则卡不回数据。
  */
uint8_t RC522_ReadBlock(uint8_t block, uint8_t buf[16]);

/**
  * 函    数：写 M1 卡一块（16 字节，覆盖写）
  * 参    数：block 块地址 0~63
  *           buf   要写的 16 字节数据
  * 返 回 值：0 = 成功；非 0 = 失败（RC522_ERR）
  * 注    意：对齐例程 …/RC522/HARDWARE/rc522.c:1004-1045 的 PcdWrite，
  *           分两步：先发 0xA0 + 块号 + CRC，卡回 4 bit 应答（低 4 位 = 0x0A 为 ACK）；
  *           再发 16 字节数据 + CRC，卡再回一次 4 bit ACK。两步都成功才算成功。
  *           ⚠ 块 0 是厂商区不可写；块 3/7/11…（每扇区最后一块）是控制块，
  *           写错会锁死整个扇区。只写数据块（每扇区的 1、2 块）。
  *           ⚠ 同 RC522_AuthSector：调用前卡片必须已选卡并通过认证。
  */
uint8_t RC522_WriteBlock(uint8_t block, const uint8_t buf[16]);

/**
  * 函    数：查询最近一次读到的卡（不访问芯片）
  * 参    数：uid 输出 4 字节卡号，可传 NULL；tag_type 输出类型，可传 NULL
  * 返 回 值：1 = 卡仍在场；0 = 当前没有卡
  * 注    意：给 CLI 的 `rfid` 命令用。以前 CLI 直接调 RC522_ReadUid，
  *           会和 RC522_Task 抢同一颗芯片（读走就 HALT，Task 下一轮误判
  *           "卡被拿走"），所以改成只读这份由 Task 维护的缓存。
  */
uint8_t RC522_GetLastCard(uint8_t uid[4], uint16_t *tag_type);

/**
  * 函    数：寻卡->防冲突->选卡->认证->读块->休眠，一枪到底（对齐例程 14 的 RC522_Read）
  * 参    数：block 块地址；key 6 字节 KEY A；uid/buf 输出，可传 0
  * 返 回 值：1 = 读到；0 = 没卡/认证失败/读失败
  */
uint8_t RC522_ReadCardBlock(uint8_t block, const uint8_t key[6],
                            uint8_t uid[4], uint8_t buf[16]);

/**
  * 函    数：主循环轮询任务
  * 参    数：无
  * 返 回 值：无
  * 注    意：内部按 RC522_POLL_MS 限速，调用方每圈直接调即可。
  *           只在「新卡出现 / 换了一张卡 / 卡拿走」时打印，
  *           不会同一张卡每 300ms 刷一行。
  */
void RC522_Task(void);

#endif /* __RC522_H */
