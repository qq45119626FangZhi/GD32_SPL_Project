#include "Dri_Uart.h"
#include "Dri_Gpio.h"
#include "Dri_Clock.h"
#include "stm32f10x_rcc.h"
#include "stm32f10x_usart.h"
#include "stdio.h"

#include "stm32f10x.h"
#include "stm32f10x_gpio.h"
#include "stm32f10x_rcc.h"
#include "stm32f10x_usart.h"

/*
 * 波特率：USART1 挂在 APB2，PCLK2 = SYSCLK（PPRE2 = DIV1）
 *   72MHz ：BRR = 72MHz / 115200 = 625，SPL 的 USART_Init() 能算对
 *   108MHz：BRR = 108MHz / 115200 = 937.5 -> 938，而 SPL 的 RCC_GetClocksFreq()
 *           只认 PLLMUL[3:0]（0111 按 ×9），会把 108MHz 算成 72MHz 给出 625，
 *           实际波特率变 76.8k 导致乱码，因此 108MHz 模式下需按真实主频修正一次。
 */
void Dri_Uart_SendByte(uint8_t byte)
{
    while (USART_GetFlagStatus(USART1, USART_FLAG_TXE) == RESET) {
    }
    USART_SendData(USART1, byte);
}

void Dri_Uart_SendString(const char *str)
{
    if (str == NULL) {
        return;
    }
    while (*str != '\0') {
        Dri_Uart_SendByte((uint8_t)(*str));
        str++;
    }
}

void Dri_Uart_Init(void)
{
    USART_InitTypeDef USART_InitStructure;
    uint32_t brr;

    /* 1. 引脚：PA9 复用推挽 / PA10 浮空输入 */
    Dri_Gpio_Uart1PinInit();

    /* 2. USART1 时钟 */
    RCC_APB2PeriphClockCmd(RCC_APB2Periph_USART1, ENABLE);

    /* 3. 参数：115200 8N1，无硬件流控，收发使能（标准库按 PCLK2 计算 BRR） */
    USART_InitStructure.USART_BaudRate            = DRI_UART_BAUD;
    USART_InitStructure.USART_WordLength          = USART_WordLength_8b;
    USART_InitStructure.USART_StopBits            = USART_StopBits_1;
    USART_InitStructure.USART_Parity              = USART_Parity_No;
    USART_InitStructure.USART_HardwareFlowControl = USART_HardwareFlowControl_None;
    USART_InitStructure.USART_Mode                = USART_Mode_Rx | USART_Mode_Tx;
    USART_Init(USART1, &USART_InitStructure);

    /* BRR 数值 = PCLK2 / 波特率（四舍五入） */
    brr = (DRI_CLOCK_SYSCLK_HZ + (DRI_UART_BAUD / 2UL)) / DRI_UART_BAUD;

#if (DRI_CLOCK_USE_108MHZ != 0)
    /* SPL 把 ×13.5 当 ×9 算成 72MHz，这里按真实主频修正；
       UE=1 时 BRR 不可写，所以必须在 USART_Cmd(ENABLE) 之前改。 */
    USART1->BRR = (uint16_t)brr;
#endif

    /* 4. 使能串口 */
    USART_Cmd(USART1, ENABLE);

    /* 5. 上电打印当前时钟与波特率配置，便于确认主频模式 */
    printf("[CLK] SYSCLK=%lu Hz, USART1 %lu 8N1, BRR=%lu\r\n",
           (unsigned long)DRI_CLOCK_SYSCLK_HZ,
           (unsigned long)DRI_UART_BAUD,
           (unsigned long)brr);
}

/* ---------------- 串口接收（中断 + 环形缓冲） ---------------- */
/*
 * 为什么用中断而不是轮询：P1/P5 每轮里有 300ms 的 vTaskDelay，期间轮询不到，
 * 而 USART1 硬件只缓存 1 个字节，人工输入一长串命令必然丢字符。
 * 环形缓冲 256 字节，一条命令远小于它。
 */
#define DRI_UART_RX_BUF_SIZE    256U

static volatile uint8_t  dri_uart_rxBuf[DRI_UART_RX_BUF_SIZE];
static volatile uint16_t dri_uart_rxHead;
static volatile uint16_t dri_uart_rxTail;

void Dri_Uart_IRQHandler(void)
{
    uint8_t byte;

    if (USART_GetFlagStatus(USART1, USART_FLAG_RXNE) != RESET) {
        uint16_t next;

        byte = (uint8_t)USART_ReceiveData(USART1);
        next = (uint16_t)((dri_uart_rxHead + 1U) % DRI_UART_RX_BUF_SIZE);
        if (next != dri_uart_rxTail) {          /* 满了就丢新字节，不覆盖旧数据 */
            dri_uart_rxBuf[dri_uart_rxHead] = byte;
            dri_uart_rxHead = next;
        }
    }

    if (USART_GetFlagStatus(USART1, USART_FLAG_ORE) != RESET) {
        (void)USART_ReceiveData(USART1);        /* 读 DR 清溢出标志 */
    }
}

void Dri_Uart_RxIrqEnable(void)
{
    dri_uart_rxHead = 0U;
    dri_uart_rxTail = 0U;

    USART_ITConfig(USART1, USART_IT_RXNE, ENABLE);

    /* FreeRTOS 要求可调用 API 的中断优先级数值 >= configLIBRARY_MAX_SYSCALL_INTERRUPT_PRIORITY(5) */
    NVIC_SetPriority(USART1_IRQn, 6U);
    NVIC_EnableIRQ(USART1_IRQn);
}

uint16_t Dri_Uart_RxCount(void)
{
    uint16_t head = dri_uart_rxHead;
    uint16_t tail = dri_uart_rxTail;

    return (uint16_t)((head >= tail) ? (head - tail)
                                     : (DRI_UART_RX_BUF_SIZE - tail + head));
}

uint8_t Dri_Uart_RxPop(uint8_t *byte)
{
    if (dri_uart_rxTail == dri_uart_rxHead) {
        return 0U;
    }
    *byte = dri_uart_rxBuf[dri_uart_rxTail];
    dri_uart_rxTail = (uint16_t)((dri_uart_rxTail + 1U) % DRI_UART_RX_BUF_SIZE);
    return 1U;
}

/* ---------------- printf 重定向 ---------------- */
#pragma import(__use_no_semihosting)

struct __FILE {
    int handle;
};
FILE __stdout;

void _sys_exit(int x)
{
    x = x;
}

void _ttywrch(int ch)
{
    ch = ch;
}

int fputc(int ch, FILE *f)
{
    (void)f;
    Dri_Uart_SendByte((uint8_t)ch);
    return ch;
}
