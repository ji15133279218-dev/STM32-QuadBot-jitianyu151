#include "stm32f10x.h"
#include "Delay.h"

// 按键引脚定义：PA3(下移) PA4(确认) PA5(返回) PA6(发送)
// 所有按键上拉输入，按下为低电平

static uint8_t key_pressed = 0; // 0=无按键, 1~4=对应按键编号

void Key_Init(void)
{
    RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOA, ENABLE);

    GPIO_InitTypeDef GPIO_InitStructure;
    GPIO_InitStructure.GPIO_Mode = GPIO_Mode_IPU;
    GPIO_InitStructure.GPIO_Pin = GPIO_Pin_3 | GPIO_Pin_4 | GPIO_Pin_5 | GPIO_Pin_6;
    GPIO_InitStructure.GPIO_Speed = GPIO_Speed_50MHz;
    GPIO_Init(GPIOA, &GPIO_InitStructure);
}

static uint8_t scan_one_pin(uint16_t pin, uint8_t key_num)
{
    if (GPIO_ReadInputDataBit(GPIOA, pin) == 0)
    {
        Delay_ms(20);
        if (GPIO_ReadInputDataBit(GPIOA, pin) == 0)
        {
            while (GPIO_ReadInputDataBit(GPIOA, pin) == 0);
            Delay_ms(20);
            return key_num;
        }
    }
    return 0;
}

void Key_Scan(void)
{
    key_pressed = 0;
    if (key_pressed == 0) key_pressed = scan_one_pin(GPIO_Pin_3, 1);
    if (key_pressed == 0) key_pressed = scan_one_pin(GPIO_Pin_4, 2);
    if (key_pressed == 0) key_pressed = scan_one_pin(GPIO_Pin_5, 3);
    if (key_pressed == 0) key_pressed = scan_one_pin(GPIO_Pin_6, 4);
}

uint8_t Key_GetNum(void)
{
    return key_pressed;
}
