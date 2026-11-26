#include "Dri_Mux.h"
#include "Dri_Gpio.h"
#include "stm32f10x_gpio.h"

/*
 * 74HC4066（U4）四路开关 → 检测线映射
 *
 * 2026-11-18 按原理图矢量线段逐条还原后定稿（此前按实测猜的“位名与针脚错位”
 * 版本已废弃）：
 *
 *   RED    -> PB4  (U4 pin13 1E / 开关1: pin1 1Y ↔ pin2 1Z)  → 闭合接 3V3
 *   YELLOW -> PB3  (U4 pin5  2E / 开关2: pin4 2Y ↔ pin3 2Z)  → 闭合接 3V3
 *   GREEN  -> PA15 (U4 pin6  3E / 开关3: pin9 3Z ↔ pin8 3Y)  → 闭合经 4k 接地
 *   BLACK  -> PB5  (U4 pin12 4E / 开关4: pin10 4Z ↔ pin11 4Y)→ 闭合经 4k 接地
 *
 * 注意：1Z/2Z 并联后经 R16 100Ω 到 3V3；3Y/4Y 并联后经 R11 3.9k + R12 100Ω 到地。
 */

void Dri_Mux_Init(void)
{
    /* 引脚配置集中在 Dri_Gpio：4052 的 S1/S2 + 4066 的 4 路使能 */
    Dri_Gpio_MuxPinInit();
    Dri_Gpio_DrivePinInit();

    /* 默认全部断开：4066 不激励，4052 选通道 0 */
    Dri_Mux_SetDrive(DRI_MUX_DRIVE_NONE);
    Dri_Mux_SelectPair(DRI_MUX_PAIR_YEL_BLK);
}

void Dri_Mux_SelectPair(uint8_t pair)
{
    switch (pair) {
    case DRI_MUX_PAIR_YEL_BLK:          /* S1=0, S2=0 */
        GPIO_ResetBits(DRI_GPIO_MUX_PORT, DRI_GPIO_MUX_S1_PIN);
        GPIO_ResetBits(DRI_GPIO_MUX_PORT, DRI_GPIO_MUX_S2_PIN);
        break;

    case DRI_MUX_PAIR_GRN_YEL:          /* S1=1, S2=0 */
        GPIO_SetBits(DRI_GPIO_MUX_PORT, DRI_GPIO_MUX_S1_PIN);
        GPIO_ResetBits(DRI_GPIO_MUX_PORT, DRI_GPIO_MUX_S2_PIN);
        break;

    case DRI_MUX_PAIR_RED_GRN:          /* S1=0, S2=1 */
        GPIO_ResetBits(DRI_GPIO_MUX_PORT, DRI_GPIO_MUX_S1_PIN);
        GPIO_SetBits(DRI_GPIO_MUX_PORT, DRI_GPIO_MUX_S2_PIN);
        break;

    case DRI_MUX_PAIR_TO_GND:           /* S1=1, S2=1 */
    default:
        GPIO_SetBits(DRI_GPIO_MUX_PORT, DRI_GPIO_MUX_S1_PIN);
        GPIO_SetBits(DRI_GPIO_MUX_PORT, DRI_GPIO_MUX_S2_PIN);
        break;
    }
}

void Dri_Mux_SetDrive(uint8_t driveMask)
{
    /* 红线：PB4（SW1，闭合接 3V3） */
    GPIO_WriteBit(DRI_GPIO_DRIVE_PORT_B, DRI_GPIO_DRIVE_B4_PIN,
                  ((driveMask & DRI_MUX_DRIVE_RED) != 0U) ? Bit_SET : Bit_RESET);

    /* 黄线：PB3（SW2，闭合接 3V3） */
    GPIO_WriteBit(DRI_GPIO_DRIVE_PORT_B, DRI_GPIO_DRIVE_B3_PIN,
                  ((driveMask & DRI_MUX_DRIVE_YELLOW) != 0U) ? Bit_SET : Bit_RESET);

    /* 绿线：PA15（SW3，闭合经 4k 接地） */
    GPIO_WriteBit(DRI_GPIO_DRIVE_PORT_A, DRI_GPIO_DRIVE_A15_PIN,
                  ((driveMask & DRI_MUX_DRIVE_GREEN) != 0U) ? Bit_SET : Bit_RESET);

    /* 黑线：PB5（SW4，闭合经 4k 接地） */
    GPIO_WriteBit(DRI_GPIO_DRIVE_PORT_B, DRI_GPIO_DRIVE_B5_PIN,
                  ((driveMask & DRI_MUX_DRIVE_BLACK) != 0U) ? Bit_SET : Bit_RESET);
}
