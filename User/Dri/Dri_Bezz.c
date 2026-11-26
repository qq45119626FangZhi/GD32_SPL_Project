#include "Dri_Bezz.h"
#include "Dri_Gpio.h"

/*
 * 2.7kHz 方波：一个周期 = 高电平 + 低电平 = 6000 次空循环
 * （原为 3000 + 3000，占空比 50%）。
 * 72MHz 下空循环每次约 3~4 个时钟周期；若实测音调偏低/偏高，等比增减周期即可。
 *
 * 音量调节（2026-11-20 用户要求把音量缩小约 3 倍）：
 *   无源蜂鸣器的响度来自方波基波，基波幅度与占空比 d 的关系约为 sin(pi*d)。
 *   d=50% 时最响；降到 20% 时基波幅度约剩 0.58 倍、平均功率约 1/3，
 *   听感明显变小而音调不变（周期保持不变）。
 *   只需改 DRI_BEZZ_DUTY_PCT：
 *     50 = 原始音量，20 = 约 1/3，10 = 约 1/6（过小会发闷甚至不响）。
 */
#define DRI_BEZZ_PERIOD      6000U
#define DRI_BEZZ_DUTY_PCT    20U
#define DRI_BEZZ_ON_CYCLE    ((DRI_BEZZ_PERIOD * DRI_BEZZ_DUTY_PCT) / 100U)
#define DRI_BEZZ_OFF_CYCLE   (DRI_BEZZ_PERIOD - DRI_BEZZ_ON_CYCLE)
#define DRI_BEZZ_CYC_PER_MS  27U   /* 约 2.7 个周期/ms */

/* 模块内部私有延时（2.7kHz 方波需要微秒级精度，不能用 vTaskDelay） */
static void Dri_Bezz_Delay(__IO uint32_t nCount)
{
    for (; nCount != 0U; nCount--) {
    }
}

void Dri_Bezz_Init(void)
{
    /* 引脚配置集中在 Dri_Gpio，本模块只负责功能行为 */
    Dri_Gpio_BezzPinInit();
    Dri_Bezz_Off();
}

void Dri_Bezz_On(void)
{
    GPIO_SetBits(DRI_GPIO_BEZZ_PORT, DRI_GPIO_BEZZ_PIN);
}

void Dri_Bezz_Off(void)
{
    GPIO_ResetBits(DRI_GPIO_BEZZ_PORT, DRI_GPIO_BEZZ_PIN);
}

void Dri_Bezz_Beep(uint16_t ms)
{
    uint32_t cycles;
    uint32_t i;

    if (ms == 0U) {
        return;
    }

    cycles = (uint32_t)ms * DRI_BEZZ_CYC_PER_MS / 10U;

    for (i = 0U; i < cycles; i++) {
        Dri_Bezz_On();
        Dri_Bezz_Delay(DRI_BEZZ_ON_CYCLE);
        Dri_Bezz_Off();
        Dri_Bezz_Delay(DRI_BEZZ_OFF_CYCLE);
    }

    Dri_Bezz_Off();
}

void Dri_Bezz_Short(void)
{
    Dri_Bezz_Beep(DRI_BEZZ_SHORT_MS);
}

void Dri_Bezz_Long(void)
{
    Dri_Bezz_Beep(DRI_BEZZ_LONG_MS);
}
