#ifndef DRI_CLOCK_H
#define DRI_CLOCK_H

#include "stm32f10x.h"

/*
 * 主频选择（一键切换）
 *   1 = 108MHz：GD32F103 扩展倍频 HSE 8MHz × 13.5（PLLMF[4:0] = 23）
 *   0 =  72MHz：标准 STM32F103 倍频   HSE 8MHz × 9
 *
 * 只改这一个宏即可在两种主频之间切换：
 *   - FreeRTOSConfig.h 的 configCPU_CLOCK_HZ 引用 DRI_CLOCK_SYSCLK_HZ，自动跟随；
 *   - Dri_Uart.c 在 108MHz 模式下自动按 108MHz 修正 BRR（SPL 只会算 72MHz）。
 */
#define DRI_CLOCK_USE_108MHZ       0

#if (DRI_CLOCK_USE_108MHZ != 0)
#define DRI_CLOCK_SYSCLK_HZ        108000000UL
#else
#define DRI_CLOCK_SYSCLK_HZ        72000000UL
#endif

/*
 * 系统时钟初始化
 * 芯片：GD32F103C8T6，HSE 8MHz
 * 总线：HCLK = SYSCLK，PCLK1(APB1) = HCLK/2，PCLK2(APB2) = HCLK
 *       72MHz ：PCLK1 = 36MHz，PCLK2 = 72MHz
 *       108MHz：PCLK1 = 54MHz，PCLK2 = 108MHz
 */
void Dri_Clock_Init(void);

#endif /* DRI_CLOCK_H */
