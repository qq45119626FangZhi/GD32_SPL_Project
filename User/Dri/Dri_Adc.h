#ifndef DRI_ADC_H
#define DRI_ADC_H

#include "stm32f10x.h"

/*
 * MCU 内部 12 位 ADC（ADC1，规则组扫描 + 轮询方式）
 *
 * 引脚以原理图为准（注意：PA0 是未连接的 ×，不能用）：
 *   ADC0 网络 -> PA1 -> ADC_Channel_1（4052 的 1Z）
 *   ADC1 网络 -> PA2 -> ADC_Channel_2（4052 的 2Z）
 * 引脚由 Dri_Gpio_AdcPinInit() 配置为模拟输入
 *
 * 采样方式：扫描模式下一路触发连续转换两个通道，避免“单通道切换”带来的
 *           首拍残留问题（之前实测单通道切换会读回同一节点电压）。
 *
 * 时钟：PCLK2 / 8 —— 108MHz 下 13.5MHz、72MHz 下 9MHz，两者都在 ADC 上限 14MHz 内。
 * 采样时间：239.5 周期，适配前端 2kΩ 串联电阻（源阻抗约 4kΩ）。
 *
 * 解耦说明：本模块只负责“把引脚转成数字量”，不含任何业务判定。
 */

#define DRI_ADC_CH_A0         0U    /* ADC0 -> PA1 -> ADC_Channel_1 */
#define DRI_ADC_CH_A1         1U    /* ADC1 -> PA2 -> ADC_Channel_2 */
#define DRI_ADC_CH_NUM        2U

/* 满量程参考（mV），板子 3V3 供电 */
#define DRI_ADC_VREF_MV       3300UL
#define DRI_ADC_FULL_SCALE    4095UL

/* 初始化 ADC1（扫描两通道）并做上电自校准 */
void Dri_Adc_Init(void);

/* 读取结果状态 */
typedef enum {
    DRI_ADC_OK = 0,
    DRI_ADC_TIMEOUT
} Dri_Adc_Status_t;

/*
 * 一次采两路：raw1z = ADC0(PA1/1Z)，raw2z = ADC1(PA2/2Z)
 * 内部完成“切 PA1 -> 触发 -> 读第 1 个 -> 切 PA2 -> 触发 -> 读第 2 个 -> 复原 PA1”，
 * 带超时保护：转换卡死时返回 DRI_ADC_TIMEOUT，调用方据此判采集故障，不允许死等。
 *
 * 注意：两路都是真实转换结果（R1）；某个指针传 0 表示不需要该路，但仍然会转换，
 *       以便两路的时序与同时采样保持一致。
 */
Dri_Adc_Status_t Dri_Adc_Read2(uint16_t *raw1z, uint16_t *raw2z, uint32_t timeoutMs);

/*
 * 单独读某一路：ch 取 DRI_ADC_CH_A0(PA1/1Z) 或 DRI_ADC_CH_A1(PA2/2Z)。
 * 内部临时切换规则组通道，读完立刻把规则组复原成 PA1，因此不影响 Dri_Adc_Read2
 * 的既有行为。内部 ADC 回退路径用它逐点采样。
 */
Dri_Adc_Status_t Dri_Adc_ReadCh(uint8_t ch, uint16_t *raw, uint32_t timeoutMs);

/* 把原始值换算成 mV（整数运算，避免浮点） */
uint32_t Dri_Adc_ToMilliVolt(uint16_t raw);

/*
 * mV -> 12 位等效原始值（按内部 ADC 的 3.3V 满量程口径换算）。
 * 用途：外部 ADC（SGM58031，16 位可变 PGA）的读数换成与既有门限同一口径，
 *       这样 P1/P5 的门限、日志、OLED 都不用改。
 */
uint16_t Dri_Adc_MilliVoltToRaw(int32_t mv);

/*
 * 给 ADC0/PA1 一个强泄放通路：把它临时配置成推挽输出并拉低 ms 毫秒，
 * 之后再恢复成模拟输入。因为 4052 的公共端直接连 PA1，悬空节点上的残压
 * 只能靠这条通路泄放掉（ADC 模拟输入是高阻，本身不泄放）。
 * 调用前务必保证 4066 四路激励全部断开，否则 3V3 会经 2k 网络灌到地。
 */
void Dri_Adc_DrainPa1(uint16_t ms);

/* 同上，作用于 ADC1/PA2（4052 的 2Z），P5 端子测量前泄放用 */
void Dri_Adc_DrainPa2(uint16_t ms);

#endif /* DRI_ADC_H */
