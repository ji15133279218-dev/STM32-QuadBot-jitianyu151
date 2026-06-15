/**
 * @file    Input.c
 * @brief   红外传感器/按键输入模块实现
 * @note    PA5: 红外传感器, 上拉输入 (0=触发/检测到物体)
 *          PB5/PB13: 预留按键 (上拉输入)
 *          消抖方案: 20ms延时去抖动 + 等待按键释放
 */

#include "stm32f10x.h"
#include "Delay.h"

/**
 * @brief  初始化GPIO输入引脚
 * @note   PA5: 红外传感器, 内部上拉输入 (未触发时引脚高电平)
 *          PB5/PB13: 预留按键, 内部上拉输入
 */
void Input_Init(void)
{
    RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOA, ENABLE);
    RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOB, ENABLE);

    GPIO_InitTypeDef GPIO_InitStructure;
    GPIO_InitStructure.GPIO_Mode = GPIO_Mode_IPU;        /* 内部上拉输入 */
    GPIO_InitStructure.GPIO_Pin = GPIO_Pin_5;              /* PA5: 红外传感器 */
    GPIO_InitStructure.GPIO_Speed = GPIO_Speed_50MHz;
    GPIO_Init(GPIOA, &GPIO_InitStructure);

    GPIO_InitStructure.GPIO_Mode = GPIO_Mode_IPU;        /* 内部上拉输入 */
    GPIO_InitStructure.GPIO_Pin = GPIO_Pin_5 | GPIO_Pin_13; /* PB5 + PB13: 预留按键 */
    GPIO_InitStructure.GPIO_Speed = GPIO_Speed_50MHz;
    GPIO_Init(GPIOB, &GPIO_InitStructure);
}

/**
 * @brief  获取红外传感器触发状态
 * @return uint8_t  KeyNum=1: 检测到触发 (PA5低电平), 0: 无触发
 * @note   消抖处理: 检测到低电平后延时20ms确认, 再等待释放后延时20ms
 */
uint8_t Input_GetNum(void)
{
    uint8_t KeyNum = 0;
    if (GPIO_ReadInputDataBit(GPIOA, GPIO_Pin_5) == 0)   /* PA5被拉低 (红外检测到物体) */
    {
        Delay_ms(20);                                     /* 消抖延时 20ms */
        while (GPIO_ReadInputDataBit(GPIOA, GPIO_Pin_5) == 0); /* 等待释放 (引脚恢复高电平) */
        Delay_ms(20);                                     /* 释放后消抖 20ms */
        KeyNum = 1;                                       /* 确认有效触发 */
    }

    return KeyNum;
}
