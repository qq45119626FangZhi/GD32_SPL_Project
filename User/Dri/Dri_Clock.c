#include "Dri_Clock.h"
#include "stm32f10x_rcc.h"
#include "stm32f10x_flash.h"

/*
 * 时钟：HSE 8MHz
 *   108MHz 模式：GD32F103 扩展倍频 × 13.5（PLLMF[4:0] = 23 = 0b10111）
 *    72MHz 模式：标准 STM32F103 倍频 × 9（PLLMUL[3:0] = 7 = 0b0111）
 * 两种模式共用 ×9 的 PLLMUL 编码，差别只在 GD32 的扩展位 PLLMF4（CFGR.bit27）。
 * 总线分频：HCLK = SYSCLK，PCLK1 = HCLK/2，PCLK2 = HCLK。
 */
void Dri_Clock_Init(void)
{
    /* 1. 先切回 HSI，再关闭 PLL，便于重新配置倍频 */
    RCC_SYSCLKConfig(RCC_SYSCLKSource_HSI);
    while (RCC_GetSYSCLKSource() != RCC_CFGR_SWS_HSI) {
    }

    RCC_PLLCmd(DISABLE);
    while (RCC_GetFlagStatus(RCC_FLAG_PLLRDY) != RESET) {
    }

    /* 2. HSE 使能并等待起振；起不来就留在 HSI 8MHz，避免死等 */
    RCC_HSEConfig(RCC_HSE_ON);
    if (RCC_WaitForHSEStartUp() != SUCCESS) {
        SystemCoreClock = 8000000UL;
        return;
    }

    /* 3. Flash：48~108MHz 一律 2 个等待周期 + 预取（GD32 手册允许 2WS 到 108MHz） */
    FLASH_SetLatency(FLASH_Latency_2);
    FLASH_PrefetchBufferCmd(FLASH_PrefetchBuffer_Enable);

    /* 4. 总线分频：HCLK = SYSCLK，PCLK2 = HCLK，PCLK1 = HCLK/2 */
    RCC_HCLKConfig(RCC_SYSCLK_Div1);
    RCC_PCLK2Config(RCC_HCLK_Div1);
    RCC_PCLK1Config(RCC_HCLK_Div2);

    /* 5. PLL：HSE 8MHz 不分频，先按标准库写成 ×9 的位模式（PLLMUL[3:0] = 0111） */
    RCC_PLLConfig(RCC_PLLSource_HSE_Div1, RCC_PLLMul_9);

#if (DRI_CLOCK_USE_108MHZ != 0)
    /*
     * GD32 扩展倍频：PLL 实际由 PLLMF[4:0] 解释（倍频 = 2 + PLLMF/2）。
     * 把 PLLMF4（CFGR.bit27）再置 1，PLLMF 从 00111 变成 10111 = 23，
     * 即 2 + 23/2 = 13.5，SYSCLK = 8MHz × 13.5 = 108MHz。
     * 标准库 RCC_PLLConfig 只支持 2~16 的整数倍，无法表达 13.5，
     * 因此这一位只能直接写寄存器（全工程唯一的寄存器配置点）。
     */
    RCC->CFGR |= (1UL << 27);
#endif

    /* 6. 使能 PLL 并等待锁定 */
    RCC_PLLCmd(ENABLE);
    while (RCC_GetFlagStatus(RCC_FLAG_PLLRDY) == RESET) {
    }

    /* 7. 切换系统时钟到 PLL */
    RCC_SYSCLKConfig(RCC_SYSCLKSource_PLLCLK);
    while (RCC_GetSYSCLKSource() != RCC_CFGR_SWS_PLL) {
    }

    /* 8. 更新 SystemCoreClock */
    SystemCoreClock = DRI_CLOCK_SYSCLK_HZ;
}
