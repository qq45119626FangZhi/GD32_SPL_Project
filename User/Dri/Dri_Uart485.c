#include "Dri_Uart485.h"

#include "Dri_Gpio.h"

#include "stm32f10x_rcc.h"
#include "stm32f10x_usart.h"

#include <stdio.h>

/* 通道选择：默认 USART3（PB10/PB11），见 Dri_Gpio.h 的说明 */
#if (DRI_RS485_USE_USART2 != 0)
#define DRI_RS485_USART     USART2
#define DRI_RS485_CLK       RCC_APB1Periph_USART2
#define DRI_RS485_NAME      "USART2 PA2/TX PA3/RX"
#else
#define DRI_RS485_USART     USART3
#define DRI_RS485_CLK       RCC_APB1Periph_USART3
#define DRI_RS485_NAME      "USART3 PB10/TX PB11/RX"
#endif

void Dri_Uart485_Init(void)
{
    USART_InitTypeDef us;

    Dri_Gpio_Uart485PinInit();

    RCC_APB1PeriphClockCmd(DRI_RS485_CLK, ENABLE);

    us.USART_BaudRate            = DRI_RS485_BAUD;
    us.USART_WordLength          = USART_WordLength_8b;
    us.USART_StopBits            = USART_StopBits_1;
    us.USART_Parity              = USART_Parity_No;
    us.USART_HardwareFlowControl = USART_HardwareFlowControl_None;
    us.USART_Mode                = USART_Mode_Rx | USART_Mode_Tx;
    USART_Init(DRI_RS485_USART, &us);

    USART_Cmd(DRI_RS485_USART, ENABLE);

    (void)printf("[485] %s %lu 8N1 (MAX13487E auto-dir)\r\n",
                 DRI_RS485_NAME, (unsigned long)DRI_RS485_BAUD);
}

void Dri_Uart485_SendByte(uint8_t byte)
{
    while (USART_GetFlagStatus(DRI_RS485_USART, USART_FLAG_TXE) == RESET) {
    }
    USART_SendData(DRI_RS485_USART, byte);
}

void Dri_Uart485_SendString(const char *str)
{
    if (str == 0) {
        return;
    }
    while (*str != '\0') {
        Dri_Uart485_SendByte((uint8_t)(*str));
        str++;
    }
}
