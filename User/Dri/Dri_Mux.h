#ifndef DRI_MUX_H
#define DRI_MUX_H

#include "stm32f10x.h"

/*
 * 检测前端开关控制（HEF4052 通道选择 + 74HC4066 四线激励）
 * 引脚：由 Dri_Gpio_MuxPinInit() / Dri_Gpio_DrivePinInit() 统一配置
 *
 * ---- 2026-11-18 按原理图（矢量线段逐条还原）核对定稿 ----
 *
 * 4052 HEF4052BT：PB6 = S1（网络名 IO1），PB7 = S2（网络名 IO2）
 *                  E#(6) / VEE(7) / VSS(8) 全部接 GND → 常使能，无需控制
 *
 * 4066 74HC4066D（高电平闭合）：
 *   SW1：pin1  1Y = RED    ↔ pin2 1Z  ，控制 1E = pin13 = PB4
 *   SW2：pin4  2Y = YELLOW ↔ pin3 2Z  ，控制 2E = pin5  = PB3
 *   SW3：pin9  3Z = GREEN  ↔ pin8 3Y  ，控制 3E = pin6  = PA15
 *   SW4：pin10 4Z = BLACK  ↔ pin11 4Y ，控制 4E = pin12 = PB5
 *
 * 闭合后的去向（关键：不是“四路都接 3V3”）
 *   1Z + 2Z 并联 → R16 100Ω → 3V3        ⇒ 红线、黄线 = 3V3 激励
 *   3Y + 4Y 并联 → R11 3.9kΩ → R12 100Ω → GND
 *                                        ⇒ 绿线、黑线 = 约 4kΩ 下拉到地
 *
 * 解耦说明：本模块只做“开关动作”，不含任何测量/判定业务；
 *           测量由 Dri_Adc 完成，业务由 App_Detect 完成。
 */

/* 4066 激励位定义：置 1 = 闭合该线对应的开关（按真实线名，勿再错位） */
#define DRI_MUX_DRIVE_RED         0x01U     /* bit0：红线（PB4 / SW1）→ 接 3V3 */
#define DRI_MUX_DRIVE_YELLOW      0x02U     /* bit1：黄线（PB3 / SW2）→ 接 3V3 */
#define DRI_MUX_DRIVE_GREEN       0x04U     /* bit2：绿线（PA15 / SW3）→ 接 GND */
#define DRI_MUX_DRIVE_BLACK       0x08U     /* bit3：黑线（PB5 / SW4）→ 接 GND */
#define DRI_MUX_DRIVE_NONE        0x00U     /* 全部断开（测量结束必须关闭） */

/*
 * 4052 通道号（S1=PB6 为低位；测量点固定是 1Z → PA1，即永远测 1Y 侧）
 *   0：YELLOW(1Y0) — BLACK(2Y0)     （PB6=0, PB7=0）→ P1 端子
 *   1：GREEN (1Y1) — YELLOW(2Y1)    （PB6=1, PB7=0）
 *   2：RED   (1Y2) — GREEN (2Y2)    （PB6=0, PB7=1）→ P5 端子
 *   3：节点A (1Y3) — 节点B (2Y3)    （PB6=1, PB7=1）
 *      节点A = 绿/黑线接地侧，节点B = R12 上端，故 ch3 测的是 R11 上的回路电流
 */
#define DRI_MUX_PAIR_YEL_BLK      0U
#define DRI_MUX_PAIR_GRN_YEL      1U
#define DRI_MUX_PAIR_RED_GRN      2U
#define DRI_MUX_PAIR_TO_GND       3U
#define DRI_MUX_PAIR_NUM          4U

/* 初始化：配置 4052 与 4066 引脚，全部断开 */
void Dri_Mux_Init(void);

/* 选择 4052 通道（0~3） */
void Dri_Mux_SelectPair(uint8_t pair);

/*
 * 设置 4066 激励组合：driveMask 由 DRI_MUX_DRIVE_xxx 按位或组成，
 * 置 1 的那一路闭合，把对应检测线接到 3V3 激励。
 * 每次测量结束必须调用 Dri_Mux_SetDrive(DRI_MUX_DRIVE_NONE) 断开，避免直流极化。
 */
void Dri_Mux_SetDrive(uint8_t driveMask);

#endif /* DRI_MUX_H */
