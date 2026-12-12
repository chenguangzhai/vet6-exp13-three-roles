/**
 * @file    can_tja1050.c
 * @brief   CAN1 重映射到 PD0/PD1，寄存器级 500kbps
 */
#include "can_tja1050.h"
#include "main.h"
#include "board.h"

#define CAN_TIR_STDID(id)  (((uint32_t)(id) & 0x7FFu) << 21)
#define CAN_TIR_TXRQ       (1u << 0)
#define CAN_TSR_TME_BIT(n) (1u << ((n) + 26u))
#define CAN_TSR_RQCP_BIT(n) (1u << ((n) * 8u))
#define CAN_TSR_TERR_BIT(n) (1u << ((n) * 8u + 3u))

int CAN_Init(void)
{
    uint32_t timeout;

    __HAL_RCC_CAN1_CLK_ENABLE();
    __HAL_RCC_GPIOD_CLK_ENABLE();
    __HAL_RCC_AFIO_CLK_ENABLE();

    /* CAN1 重映射 3：PD0=RX / PD1=TX。 */
    AFIO->MAPR = (AFIO->MAPR & ~AFIO_MAPR_CAN_REMAP) | AFIO_MAPR_CAN_REMAP_REMAP3;

    /* PD0 上拉输入，PD1 复用推挽 50MHz。
     * CRL 低 4bit = PD0 配置，次 4bit = PD1 配置：
     *   0x8 = 输入（上下拉由 ODR 决定，故下面置 ODR0=1 选上拉）
     *   0xB = 复用推挽输出 50MHz
     * CAN1 重映射 3 时 PD0=CAN_RX（输入）、PD1=CAN_TX（输出），
     * 原代码写 0x8B 把 PD0 配成输出、PD1 配成输入，方向是反的。 */
    GPIOD->CRL = (GPIOD->CRL & ~(0xFFu << 0)) | 0xB8u;
    GPIOD->BSRR = GPIO_PIN_0; /* PD0 输入上拉（ODR0 = 1） */

    CAN1->MCR |= CAN_MCR_INRQ;
    timeout = 0;
    while ((CAN1->MSR & CAN_MSR_INAK) == 0)
    {
        if (++timeout > 100000u) return -1;
    }

    /* 36MHz / (4 * (1 + 15 + 2)) = 500kbps。 */
    CAN1->BTR = (3u << 0) | (14u << 16) | (1u << 20);

    /* 过滤器 0：32 位掩码模式，掩码全 0 = 全收，进 FIFO0。 */
    CAN1->FMR  |= CAN_FMR_FINIT;
    CAN1->FS1R  = 1u;
    CAN1->FM1R  = 0u;
    CAN1->FFA1R = 0u;
    CAN1->sFilterRegister[0].FR1 = 0u;
    CAN1->sFilterRegister[0].FR2 = 0u;
    CAN1->FA1R  = 1u;
    CAN1->FMR  &= ~CAN_FMR_FINIT;

    CAN1->MCR &= ~CAN_MCR_INRQ;
    timeout = 0;
    while (CAN1->MSR & CAN_MSR_INAK)
    {
        if (++timeout > 100000u) return -1;
    }

    return 0;
}

int CAN_SendStd(uint16_t std_id, const uint8_t *data, uint8_t len)
{
    uint8_t mb;

    if (data == 0 || len > 8)
    {
        return -1;
    }

    for (mb = 0; mb < 3; mb++)
    {
        if (CAN1->TSR & CAN_TSR_TME_BIT(mb))
        {
            break;
        }
    }
    if (mb >= 3)
    {
        return -1;
    }

    CAN1->sTxMailBox[mb].TIR = CAN_TIR_STDID(std_id);
    CAN1->sTxMailBox[mb].TDTR = len;
    CAN1->sTxMailBox[mb].TDLR =
        ((uint32_t)data[0]) |
        ((uint32_t)(len > 1 ? data[1] : 0u) << 8) |
        ((uint32_t)(len > 2 ? data[2] : 0u) << 16) |
        ((uint32_t)(len > 3 ? data[3] : 0u) << 24);
    CAN1->sTxMailBox[mb].TDHR =
        ((uint32_t)(len > 4 ? data[4] : 0u)) |
        ((uint32_t)(len > 5 ? data[5] : 0u) << 8) |
        ((uint32_t)(len > 6 ? data[6] : 0u) << 16) |
        ((uint32_t)(len > 7 ? data[7] : 0u) << 24);

    CAN1->sTxMailBox[mb].TIR |= CAN_TIR_TXRQ;

    for (uint32_t n = 0; n < 200000u; n++)
    {
        if (CAN1->TSR & CAN_TSR_RQCP_BIT(mb))
        {
            return (CAN1->TSR & CAN_TSR_TERR_BIT(mb)) ? -1 : 0;
        }
    }

    return -1;
}

int CAN_PollStd(uint16_t *std_id, uint8_t *data, uint8_t *len)
{
    if ((CAN1->RF0R & CAN_RF0R_FMP0) == 0)
    {
        return 0;
    }

    if (std_id != 0)
    {
        *std_id = (uint16_t)((CAN1->sFIFOMailBox[0].RIR >> 21) & 0x7FFu);
    }
    if (len != 0)
    {
        *len = (uint8_t)(CAN1->sFIFOMailBox[0].RDTR & 0x0Fu);
    }
    if (data != 0)
    {
        uint32_t lo = CAN1->sFIFOMailBox[0].RDLR;
        uint32_t hi = CAN1->sFIFOMailBox[0].RDHR;
        uint8_t n = (len != 0) ? *len : 8u;

        data[0] = (uint8_t)lo;
        data[1] = (uint8_t)(lo >> 8);
        data[2] = (uint8_t)(lo >> 16);
        data[3] = (uint8_t)(lo >> 24);
        data[4] = (uint8_t)hi;
        data[5] = (uint8_t)(hi >> 8);
        data[6] = (uint8_t)(hi >> 16);
        data[7] = (uint8_t)(hi >> 24);
        (void)n;
    }

    CAN1->RF0R |= CAN_RF0R_RFOM0;

    return 1;
}