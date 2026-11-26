#ifndef APP_DETECT_H
#define APP_DETECT_H

#include "stm32f10x.h"

/*
 * P1 端子漏液检测（独立 FreeRTOS 任务）
 *
 * 依赖链（单向，便于解耦）：
 *   App_Detect（业务：时序 / 采样 / 判定 / 显示 / 报警）
 *        -> Dri_Mux（4052 选通 + 4066 激励）
 *        -> Dri_Adc（ADC 采样与 mV 换算）
 *        -> Int_Oled（本地显示）、Dri_Bezz（蜂鸣报警）
 *
 * 接线（2026-11-19 四线式定稿，已实机验收）：
 *   P1 端子 pin1 黄线 = YELLOW 网络、pin2 黑线 = BLACK 网络 -> 4052 ch0
 *   激励 = YELLOW 加 3V3（4066 SW2 / PB3，经 R16 100Ω）
 *   下拉 = BLACK 经 4066 SW4 / PB5 -> 节点A -> R11 3.9k + R12 100Ω -> GND
 *   采样 = 2Z / ADC1 / AIN1（BLACK 节点），PGA ±4.096V
 *   模型 V = 3.3 × 4k / (4.1k + R水)：干燥 0mV / 短接 3.2V / 100k 水阻 127mV
 *
 * 测量时序：
 *   断开全部激励 -> 选通 ch0 -> 泄放 20ms + 空读 + 再泄放 10ms
 *   -> 加激励保持 300ms -> 单次采样 -> 立刻断电
 *
 * 判定（mV，内部/外部 ADC 通用）：
 *   >= 8mV 判漏水，<= 4mV 解除，中间回差保持上一状态。
 *
 * 报警：浸水时 响 100ms / 停 ≈1s 循环；未浸水立即静音。
 *
 * P5 通道（2026-11-19 启用，APP_DETECT_P5_ENABLE=1，已实机验收）：
 *   P5 端子 pin1 红线 = RED 网络、pin2 黑线 = GREEN 网络。
 *   ⚠️ P5 的黑线走 GREEN 网络，与 P1 的黑线（BLACK 网络）不是同一根线。
 *   激励 = RED 加 3V3（4066 SW1 / PB4，经 R16 100Ω）
 *   下拉 = GREEN 经 4066 SW3 / PA15 -> 节点A -> R11 3.9k + R12 100Ω -> GND
 *   通道 = ch1（PB6=1,PB7=0），采样 1Z / ADC0 / AIN0（GREEN 节点），PGA ±2.048V
 *   ⚠️ ch2 的 2Y2/R27（GREEN→2Z）支路实机不通，不能改回 ch2 读 2Z。
 *
 * 报警：P1/P5 各自判定均可拉响蜂鸣器与继电器（P5 由 P5_ALARM_ENABLE 控制）。
 *
 * 输出：OLED（主屏检测信息 / 扩展屏 V1~V10）
 *       + RS485 每轮 $LD / $VS 两行；调试串口只保留上电信息与命令响应。
 *
 * R1（真实双通道采样）：
 *   每轮采样由 Dri_Adc_Read2() 真实转换两路 —— ADC0=PA1(4052 1Z) 与 ADC1=PA2(4052 2Z)，
 *   不再把第一路的值复制给第二路。P1 判定仍然只看 PA1 那一路，行为不变。
 *
 * R2（V1~V10 十点电压扫描）：
 *   按需求文档 §四「电压测量总表」的顺序，在 P1 循环的空闲等待里每 2s 扫一轮，
 *   串口输出两行 [VS]（每点 raw/mV）。扫描只读电压、不做判定，
 *   每步严格“断激励 -> 选通道 -> 泄放 -> 加激励 -> 稳定 20ms -> 读取”。
 */

/* 初始化 Dri_Mux / Dri_Adc 并创建检测任务（调度器启动前调用） */
void App_Detect_Init(void);

/* 最近一轮采样是否成功（1 = 成功） */
uint8_t App_Detect_IsOk(void);

/* 最近一轮的原始 ADC 值 */
uint16_t App_Detect_GetRaw(void);

/* 最近一轮的电压（mV） */
uint32_t App_Detect_GetVoltMv(void);

/* 最近一轮的判定结果（1 = 漏水） */
uint8_t App_Detect_IsLeak(void);

/* ---------------- P5 通道（新增，仅测量/显示） ---------------- */
uint16_t App_Detect_GetP5Raw(void);
uint32_t App_Detect_GetP5VoltMv(void);
uint8_t  App_Detect_IsP5Leak(void);

/* ---------------- 阶段二：断线 / 水浸 / 定位 ---------------- */

/* 最近一轮判定：1 = 断线，0 = 正常 */
uint8_t App_Detect_IsLineBreak(void);

/* 水浸状态：0 = 干燥，1 = 水浸，2 = 未知（读数不满足任何一种模式） */
uint8_t App_Detect_GetWetState(void);

/* 综合故障：断线 或 水浸 任一成立返回 1（不含 P1 漏水判定） */
uint8_t App_Detect_IsLineFault(void);

/* 定位距离，单位 0.1m；APP_DETECT_L1_INVALID(-2147483647) 表示无效 */
int32_t App_Detect_GetL1DeciMeter(void);

/* VA1B1 = V9 - V10、VA2B2 = V5 - V6，单位 mV */
int32_t App_Detect_GetVa1b1Mv(void);
int32_t App_Detect_GetVa2b2Mv(void);

/* 最近一轮 V1~V10（idx = 0~9 对应 V1~V10），未扫描到返回 0 */
uint16_t App_Detect_GetV(uint8_t idx);

/* 最近一轮 V1~V10 的 mV（idx = 0~9），判据就是用这一组值 */
uint32_t App_Detect_GetVMv(uint8_t idx);

/*
 * 读数是否可信：1 = 与上一轮同点一致（两轮最大差值 ≤200~300 raw），
 * 0 = 悬空节点漂移（此时 V1~V10 只能当"有无回路"的参考，不能当电压）。
 */
uint8_t App_Detect_IsVStable(void);

/* 两轮同点的最大差值（原始 ADC），用于现场判断前端是否已修好 */
uint16_t App_Detect_GetVJitter(void);

/* 当前实际使用的 ADC：1 = 外部 SGM58031，0 = 内部 ADC（回退） */
uint8_t App_Detect_IsAdcExternal(void);

#endif /* APP_DETECT_H */
