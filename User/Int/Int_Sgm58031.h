#ifndef INT_SGM58031_H
#define INT_SGM58031_H

#include "stm32f10x.h"

/*
 * 外部 ADC：SGM58031XMS10G/TR（16 位 ΔΣ，I2C，内置 PGA）
 *
 * 原理图（U5，MSOP-10）：
 *   1 ADDR        2 ALERT/RDY   3 GND        4 AIN0
 *   5 AIN1        6 AIN2        7 AIN3/VREFIN 8 VDD
 *   9 SDA        10 SCL
 *   AIN0/AIN1 接在 ADC0/ADC1 网络上（= 4052 的 1Z/2Z = MCU PA1/PA2 同一对节点），
 *   AIN3/VREFIN 接 U3 TL431 产生的 ADC_VREF，输入侧有 2k + 100nF 的 RC 滤波。
 *   ADDR 接地 -> 7 位地址 0x48；VDD = 3V3，SCL_1/SDA_1 各 4.7kΩ 上拉到 3V3。
 *
 * 本模块只做"把某个 AIN 对 GND 的电压读成 mV"，不含任何检测业务。
 * 寄存器与 ADS1115 兼容：
 *   0x00 Conversion，0x01 Config
 *   Config: OS[15] MUX[14:12] PGA[11:9] MODE[8] DR[7:5] COMP[4:0]
 *   单端 MUX：AIN0=100(4) AIN1=101(5) AIN2=110(6) AIN3=111(7)
 *
 * I2C 走外部 ADC 专用软件 I2C（PB8=SCL_1，PB9=SDA_1，见 Dri_I2cSoft2），
 * 与 OLED 那一路（PB1/PB2）完全独立；读取时把 SDA 临时切成输入。
 */

/* AIN 通道号 */
#define INT_SGM58031_AIN0        0U
#define INT_SGM58031_AIN1        1U
#define INT_SGM58031_AIN2        2U
#define INT_SGM58031_AIN3        3U

/* PGA 档位（值 = 寄存器编码） */
#define INT_SGM58031_PGA_6144    0U      /* ±6.144V */
#define INT_SGM58031_PGA_4096    1U      /* ±4.096V */
#define INT_SGM58031_PGA_2048    2U      /* ±2.048V */
#define INT_SGM58031_PGA_1024    3U      /* ±1.024V */
#define INT_SGM58031_PGA_0512    4U      /* ±0.512V */
#define INT_SGM58031_PGA_0256    5U      /* ±0.256V */

/* 从机地址（由 ADDR 引脚决定） */
#define INT_SGM58031_ADDR_BASE   0x48U
#define INT_SGM58031_ADDR_NUM    4U      /* 0x48~0x4B */

/*
 * 初始化：在 0x48~0x4B 里探测器件，找到一个就锁定地址并写一次配置。
 * 返回 1 = 找到并配置成功，0 = 总线上没有该器件。
 */
uint8_t Int_Sgm58031_Init(void);

/* 是否已成功初始化 */
uint8_t Int_Sgm58031_IsPresent(void);

/* 锁定的 7 位从机地址（未找到时为 0） */
uint8_t Int_Sgm58031_GetAddr(void);

/*
 * 读单个 AIN 对 GND 的电压（单端，单次转换）：
 *   ain 取 INT_SGM58031_AINx，pga 取 INT_SGM58031_PGA_xxxx，
 *   结果写入 *mv（mV，可为负），返回 1 = 成功，0 = I2C/超时失败。
 */
uint8_t Int_Sgm58031_ReadSeMv(uint8_t ain, uint8_t pga, int32_t *mv);

#endif /* INT_SGM58031_H */
