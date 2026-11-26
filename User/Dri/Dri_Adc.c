#include "Dri_Adc.h"
#include "Dri_Gpio.h"
#include "stm32f10x_adc.h"
#include "stm32f10x_rcc.h"
#include "stm32f10x_gpio.h"

void Dri_Adc_Init(void)
{
    ADC_InitTypeDef adc;

    /* 1. 引脚：PA1（ADC0）/ PA2（ADC1）模拟输入（引脚配置统一在 Dri_Gpio） */
    Dri_Gpio_AdcPinInit();

    /* 2. ADC1 时钟 */
    RCC_APB2PeriphClockCmd(RCC_APB2Periph_ADC1, ENABLE);

    /* 3. ADC 时钟分频：PCLK2/8（108MHz -> 13.5MHz，72MHz -> 9MHz，均 ≤14MHz 上限） */
    RCC_ADCCLKConfig(RCC_PCLK2_Div8);

    /* 4. 独立模式、单次单通道、单次序列、软件触发、右对齐
     *    ⚠️ 关闭扫描，只读 PA1(ADC_Channel_1)。
     *       板级 PA1/PA2 实测短接，扫描模式反而让每次触发多一次转换，
     *       对高阻节点电荷造成额外干扰，导致干燥基线逐轮飘高。 */
    adc.ADC_Mode               = ADC_Mode_Independent;
    adc.ADC_ScanConvMode       = DISABLE;
    adc.ADC_ContinuousConvMode = DISABLE;
    adc.ADC_ExternalTrigConv   = ADC_ExternalTrigConv_None;
    adc.ADC_DataAlign          = ADC_DataAlign_Right;
    adc.ADC_NbrOfChannel       = 1U;
    ADC_Init(ADC1, &adc);

    /* 5. 规则组序列：只配 PA1（ADC_Channel_1，4052 公共端） */
    ADC_RegularChannelConfig(ADC1, ADC_Channel_1, 1U, ADC_SampleTime_239Cycles5);

    /* 6. 使能 + 上电自校准 */
    ADC_Cmd(ADC1, ENABLE);

    ADC_ResetCalibration(ADC1);
    while (ADC_GetResetCalibrationStatus(ADC1) == SET) {
    }

    ADC_StartCalibration(ADC1);
    while (ADC_GetCalibrationStatus(ADC1) == SET) {
    }
}

/*
 * 忙等计数的超时换算（粗略）：一次 while 迭代含一次库函数调用，
 * 72MHz 下约 3~5us 量级，这里按 3000 次/ms 估算，只用于判“转换卡死”，
 * 不追求精确的毫秒精度。
 */
#define DRI_ADC_LOOPS_PER_MS   3000UL

/* 等 EOC，budget 递减；返回 0 表示超时 */
static uint8_t Dri_Adc_WaitEoc(uint32_t *budget)
{
    while (ADC_GetFlagStatus(ADC1, ADC_FLAG_EOC) == RESET) {
        if (*budget == 0UL) {
            return 0U;
        }
        (*budget)--;
    }
    return 1U;
}

/* 把规则组第 1 个通道设成指定通道（PA1 或 PA2） */
static void Dri_Adc_SetRank1(uint8_t ch)
{
    ADC_RegularChannelConfig(ADC1,
                             (ch == DRI_ADC_CH_A1) ? ADC_Channel_2 : ADC_Channel_1,
                             1U, ADC_SampleTime_239Cycles5);
}

/*
 * 单通道转换一次：先切规则组到 ch，再软件触发、等 EOC、读 DR。
 * 返回 0 表示超时（规则组已复原成 PA1）。
 */
static uint8_t Dri_Adc_ConvertOnce(uint8_t ch, uint16_t *raw, uint32_t timeoutMs)
{
    uint32_t budget = timeoutMs * DRI_ADC_LOOPS_PER_MS;

    Dri_Adc_SetRank1(ch);
    (void)ADC_GetConversionValue(ADC1);         /* 清掉可能残留的 EOC/DR */
    ADC_SoftwareStartConvCmd(ADC1, ENABLE);

    if (Dri_Adc_WaitEoc(&budget) == 0U) {
        Dri_Adc_SetRank1(DRI_ADC_CH_A0);        /* 复原成 PA1 */
        return 0U;
    }

    *raw = ADC_GetConversionValue(ADC1);        /* 读 DR 同时清 EOC */
    return 1U;
}

/*
 * R1：真正的双通道采样 —— 依次转换 ADC0(PA1/1Z) 与 ADC1(PA2/2Z) 两个通道，
 * 两路各得一个真实转换结果（旧实现只转 PA1，raw2z 直接复制 raw1z）。
 * 顺序固定为 PA1 在前，保证主流程（P1）拿到的第一路不受影响；
 * 读完把规则组复原成 PA1，单通道模式的配置与行为保持不变。
 */
Dri_Adc_Status_t Dri_Adc_Read2(uint16_t *raw1z, uint16_t *raw2z, uint32_t timeoutMs)
{
    uint16_t v1 = 0U;
    uint16_t v2 = 0U;

    if (timeoutMs == 0UL) {
        timeoutMs = 1UL;
    }

    /* 第 1 路：ADC0 -> PA1 -> 4052 的 1Z */
    if (Dri_Adc_ConvertOnce(DRI_ADC_CH_A0, &v1, timeoutMs) == 0U) {
        return DRI_ADC_TIMEOUT;
    }

    /* 第 2 路：ADC1 -> PA2 -> 4052 的 2Z */
    if (Dri_Adc_ConvertOnce(DRI_ADC_CH_A1, &v2, timeoutMs) == 0U) {
        return DRI_ADC_TIMEOUT;
    }

    Dri_Adc_SetRank1(DRI_ADC_CH_A0);            /* 复原成 PA1，保证主流程行为不变 */

    if (raw1z != 0) {
        *raw1z = v1;
    }
    if (raw2z != 0) {
        *raw2z = v2;
    }

    return DRI_ADC_OK;
}

Dri_Adc_Status_t Dri_Adc_ReadCh(uint8_t ch, uint16_t *raw, uint32_t timeoutMs)
{
    uint32_t budget;
    uint16_t v;

    if (raw == 0) {
        return DRI_ADC_TIMEOUT;
    }
    if (timeoutMs == 0UL) {
        timeoutMs = 1UL;
    }
    budget = timeoutMs * DRI_ADC_LOOPS_PER_MS;

    Dri_Adc_SetRank1(ch);

    (void)ADC_GetConversionValue(ADC1);          /* 清掉可能残留的 EOC/DR */
    ADC_SoftwareStartConvCmd(ADC1, ENABLE);

    if (Dri_Adc_WaitEoc(&budget) == 0U) {
        Dri_Adc_SetRank1(DRI_ADC_CH_A0);         /* 复原成 PA1 */
        return DRI_ADC_TIMEOUT;
    }
    v = ADC_GetConversionValue(ADC1);

    Dri_Adc_SetRank1(DRI_ADC_CH_A0);             /* 复原成 PA1，保证主流程行为不变 */
    *raw = v;

    return DRI_ADC_OK;
}

uint32_t Dri_Adc_ToMilliVolt(uint16_t raw)
{
    return ((uint32_t)raw * DRI_ADC_VREF_MV) / DRI_ADC_FULL_SCALE;
}

uint16_t Dri_Adc_MilliVoltToRaw(int32_t mv)
{
    if (mv <= 0L) {
        return 0U;
    }
    if (mv >= (int32_t)DRI_ADC_VREF_MV) {
        return (uint16_t)DRI_ADC_FULL_SCALE;
    }
    return (uint16_t)((mv * (int32_t)DRI_ADC_FULL_SCALE) / (int32_t)DRI_ADC_VREF_MV);
}

/* 粗延时（不引 FreeRTOS 依赖，只用于泄放这种毫秒级场合） */
static void Dri_Adc_DelayMs(uint32_t ms)
{
    volatile uint32_t n;

    while (ms != 0U) {
        for (n = 0U; n < 12000U; n++) {
        }
        ms--;
    }
}

void Dri_Adc_DrainPa1(uint16_t ms)
{
    GPIO_InitTypeDef gpio;

    if (ms == 0U) {
        return;
    }

    /*
     * PA1 平时是模拟输入（高阻），4052 公共端上的残压没有泄放回路。
     * 这里临时把它变成推挽输出并输出低电平，相当于把公共端短到地，
     * 让悬空节点的电荷迅速放掉，然后再恢复模拟输入继续转换。
     */
    gpio.GPIO_Pin   = GPIO_Pin_1;
    gpio.GPIO_Speed = GPIO_Speed_2MHz;
    gpio.GPIO_Mode  = GPIO_Mode_Out_PP;
    GPIO_Init(GPIOA, &gpio);
    GPIO_ResetBits(GPIOA, GPIO_Pin_1);

    Dri_Adc_DelayMs((uint32_t)ms);

    /* 恢复模拟输入，供 ADC 继续使用 */
    gpio.GPIO_Pin   = GPIO_Pin_1;
    gpio.GPIO_Speed = GPIO_Speed_2MHz;
    gpio.GPIO_Mode  = GPIO_Mode_AIN;
    GPIO_Init(GPIOA, &gpio);
}

void Dri_Adc_DrainPa2(uint16_t ms)
{
    GPIO_InitTypeDef gpio;

    if (ms == 0U) {
        return;
    }

    /* 与 PA1 同理：4052 的 2Z 直接连 PA2，需要一条低阻对地通路放掉残压 */
    gpio.GPIO_Pin   = GPIO_Pin_2;
    gpio.GPIO_Speed = GPIO_Speed_2MHz;
    gpio.GPIO_Mode  = GPIO_Mode_Out_PP;
    GPIO_Init(GPIOA, &gpio);
    GPIO_ResetBits(GPIOA, GPIO_Pin_2);

    Dri_Adc_DelayMs((uint32_t)ms);

    gpio.GPIO_Pin   = GPIO_Pin_2;
    gpio.GPIO_Speed = GPIO_Speed_2MHz;
    gpio.GPIO_Mode  = GPIO_Mode_AIN;
    GPIO_Init(GPIOA, &gpio);
}
