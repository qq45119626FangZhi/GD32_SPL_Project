#ifndef DRI_UART485_H
#define DRI_UART485_H

#include "stm32f10x.h"

/*
 * RS485 上报通道（需求文档 §二.1 / §二.2 / §五.1，B 项 2026-11-19）
 *
 * 收发器：U3 MAX13487EESA+（自动方向，无 DE/RE 控制脚）
 * 接线（按原理图）：RS485_RX <- RO <- PB11，RS485_TX -> DI -> PB10
 *                   即 USART3：TX = PB10，RX = PB11
 * 参数：9600 8N1（长线更稳；要提速改 DRI_RS485_BAUD，并保证两端一致）
 *
 * ⚠️ 不要改成 USART2（PA2/PA3）：PA2 是 4052 的 2Z / ADC1 节点，
 *    与 P1 漏液检测冲突。见 Dri_Gpio.h 的 DRI_RS485_USE_USART2 说明。
 *
 * 只做发送：本板 RS485 是"从机上报"，暂不接收主机命令（命令仍走 USART1）。
 */

#define DRI_RS485_BAUD      9600UL

/* 初始化引脚 + USART3（调度器启动前调用，或任务里一次性调用） */
void Dri_Uart485_Init(void);

/* 阻塞发送（等待 TXE），9600 下约 1ms/字节 */
void Dri_Uart485_SendByte(uint8_t byte);
void Dri_Uart485_SendString(const char *str);

#endif /* DRI_UART485_H */
