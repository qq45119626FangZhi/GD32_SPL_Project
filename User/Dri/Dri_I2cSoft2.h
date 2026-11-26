#ifndef DRI_I2CSOFT2_H
#define DRI_I2CSOFT2_H

#include "stm32f10x.h"

/*
 * 软件 I2C 底层（总线 2，外部 ADC 专用）
 * 引脚：PB8 = SCL_1，PB9 = SDA_1（由 Dri_Gpio_AdcI2cPinInit() 配置为推挽输出、默认高）
 * 板上 R17/R18 各 4.7kΩ 上拉到 3V3，从机为 U5 SGM58031（ADDR 接地，7 位地址 0x48）。
 *
 * 说明：
 *   1. 与 OLED 那一路（Dri_I2cSoft，PB1/PB2）完全独立，互不影响；
 *   2. 引脚推挽输出，写时钟第 9 拍临时切换 SDA 为输入采 ACK，读完恢复推挽输出高；
 *   3. 时序约 200kHz；全部使用标准外设库 GPIO 接口。
 */

/* 初始化引脚并释放总线（SCL/SDA 都为高） */
void Dri_I2cSoft2_Init(void);

/*
 * 总线恢复：从机在事务中被复位会一直拉住 SDA，导致后续全部 NACK。
 * 这里 SDA 放开为输入，发 9 个 SCL 脉冲把从机的移位寄存器走完，再补一个 STOP。
 * 建议在每次探测/初始化前调用一次（毫秒级，不影响测量时序）。
 */
void Dri_I2cSoft2_BusRecover(void);

/* 起始 / 停止条件 */
void Dri_I2cSoft2_Start(void);
void Dri_I2cSoft2_Stop(void);

/* 重复起始（写寄存器地址后转读数据用） */
void Dri_I2cSoft2_StartRepeat(void);

/* 带应答采集的写字节：返回 1 = 从机回了 ACK，0 = NACK/无器件 */
uint8_t Dri_I2cSoft2_WriteByteAck(uint8_t byte);

/* 读一个字节（期间 SDA 为输入）：ack=1 主机回 ACK，ack=0 回 NACK */
uint8_t Dri_I2cSoft2_ReadByteAck(uint8_t ack);

#endif /* DRI_I2CSOFT2_H */
