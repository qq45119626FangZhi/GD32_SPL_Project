#include "Dri_Relay.h"
#include "Dri_Gpio.h"
#include "stm32f10x_gpio.h"

/* 上一次设置的状态，供查询用（引脚电平以硬件为准） */
static uint8_t dri_relay_on;

void Dri_Relay_Init(void)
{
    Dri_Gpio_RelayPinInit();        /* PB14 推挽输出，默认低 = 断开 */
    dri_relay_on = 0U;
}

void Dri_Relay_Set(uint8_t on)
{
    if (on != 0U) {
        GPIO_SetBits(DRI_GPIO_RELAY_PORT, DRI_GPIO_RELAY_PIN);
        dri_relay_on = 1U;
    } else {
        GPIO_ResetBits(DRI_GPIO_RELAY_PORT, DRI_GPIO_RELAY_PIN);
        dri_relay_on = 0U;
    }
}

uint8_t Dri_Relay_IsOn(void)
{
    return dri_relay_on;
}
