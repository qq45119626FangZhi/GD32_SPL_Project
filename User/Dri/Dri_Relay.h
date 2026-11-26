#ifndef DRI_RELAY_H
#define DRI_RELAY_H

#include "stm32f10x.h"

/*
 * 继电器（K1）驱动 —— 报警联动用
 *
 * 硬件（按原理图）：PB14 -> R30 2k -> Q4(NPN) -> K1 线圈，高电平吸合。
 * 引脚配置在 Dri_Gpio_RelayPinInit()，本模块只负责"开/关 + 状态查询"，
 * 不含任何判定业务（判定在 App 层）。
 *
 * 上电默认断开：Dri_Relay_Init() 会把引脚拉低。
 */

/* 初始化引脚并确保断开 */
void Dri_Relay_Init(void);

/* 1 = 吸合，0 = 断开 */
void Dri_Relay_Set(uint8_t on);

/* 当前状态（1 = 吸合） */
uint8_t Dri_Relay_IsOn(void);

#endif /* DRI_RELAY_H */
