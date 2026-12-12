/**
 * @file    can_tja1050.h
 * @brief   VET6 板载 CAN（PD0=RX / PD1=TX，TJA1050T 收发器）
 *
 * 这两个脚是 CAN1 的 **重映射 2**（默认 PA11/PA12），必须开 AFIO remap。
 * 直接操作 CAN 寄存器，不依赖 CubeMX 的 CAN 配置；500kbps @ APB1=36MHz。
 * 过滤器配成“全收”，收到的帧进 FIFO0，轮询读取。
 */
#ifndef CAN_TJA1050_H
#define CAN_TJA1050_H

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/* 返回 0 成功；-1 初始化超时。 */
int  CAN_Init(void);

/* 标准帧发送；返回 0 成功，-1 无空邮箱/发送错误。 */
int  CAN_SendStd(uint16_t std_id, const uint8_t *data, uint8_t len);

/* 轮询收一帧；返回 1=收到，0=没有。 */
int  CAN_PollStd(uint16_t *std_id, uint8_t *data, uint8_t *len);

#ifdef __cplusplus
}
#endif

#endif /* CAN_TJA1050_H */