/**
 * @file    LED.c
 * @brief   状态指示灯模块实现
 * @note    PA12: LED1 (绿色, 低电平亮)
 *          PA15: LED2 (红色, 低电平亮, 复用JTDI需禁用JTAG)
 *          GPIO_PinRemapConfig(GPIO_Remap_SWJ_JTAGDisable, ENABLE) 释放PA15
 *          闪烁功能通过 extern LED_State 和 LED_DelayCnt 在main循环中驱动
 */

#include "stm32f10x.h"
#include "Delay.h"

/* 外部声明的闪烁状态变量 (在main.c中定义) */
extern volatile uint8_t LED_State;        /* 闪烁状态: 0=停止, 1=闪烁中 */
extern volatile uint16_t LED_DelayCnt;    /* 闪烁延时计数器 */

/**
 * @brief  初始化LED引脚
 * @note   PA12: 推挽输出, 初始高电平 (灯灭)
 *         PA15: 默认复用JTDI, 需通过重映射禁用JTAG来释放为GPIO
 *               GPIO_PinRemapConfig(GPIO_Remap_SWJ_JTAGDisable, ENABLE)
 *               将JTAG禁用, 仅保留SWD (SWDIO+SWCLK), 释放PA15/JTDI
 */
void LED_Init(void)
{
    /* 使能GPIOA和AFIO时钟 (AFIO用于引脚重映射) */
    RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOA | RCC_APB2Periph_AFIO, ENABLE);

    /* 禁用JTAG, 保留SWD, 释放PA15/JTDI作为普通GPIO使用 */
    GPIO_PinRemapConfig(GPIO_Remap_SWJ_JTAGDisable, ENABLE);

    /* 初始化PA12和PA15为推挽输出 */
    GPIO_InitTypeDef GPIO_InitStructure;
    GPIO_InitStructure.GPIO_Mode = GPIO_Mode_Out_PP;
    GPIO_InitStructure.GPIO_Pin = GPIO_Pin_12 | GPIO_Pin_15;
    GPIO_InitStructure.GPIO_Speed = GPIO_Speed_50MHz;
    GPIO_Init(GPIOA, &GPIO_InitStructure);

    /* 初始状态: 两灯全灭 (高电平) */
    GPIO_SetBits(GPIOA, GPIO_Pin_12 | GPIO_Pin_15);
}

/**
 * @brief  LED1亮 (PA12输出低电平)
 */
void LED1_ON(void)
{
    GPIO_ResetBits(GPIOA, GPIO_Pin_12);
}

/**
 * @brief  LED1灭 (PA12输出高电平)
 */
void LED1_OFF(void)
{
    GPIO_SetBits(GPIOA, GPIO_Pin_12);
}

/**
 * @brief  LED2亮 (PA15输出低电平)
 */
void LED2_ON(void)
{
    GPIO_ResetBits(GPIOA, GPIO_Pin_15);
}

/**
 * @brief  LED2灭 (PA15输出高电平)
 */
void LED2_OFF(void)
{
    GPIO_SetBits(GPIOA, GPIO_Pin_15);
}

/**
 * @brief  启动LED交替闪烁
 * @note   设置LED_State=1, 主循环中的状态机检测到此标志后开始交替闪烁
 *         LED_DelayCnt清零, 重新计时
 *         闪烁节拍: 由main循环中的12个主循环周期控制 (~300ms切换一次)
 */
void LED_StartBlink(void)
{
    LED_State = 1;          /* 进入闪烁状态 */
    LED_DelayCnt = 0;        /* 重置闪烁计数器 */
}

/**
 * @brief  停止LED交替闪烁
 * @note   设置LED_State=0, 主循环状态机停止闪烁
 *         同时将两灯全部关闭 (高电平)
 */
void LED_StopBlink(void)
{
    LED_State = 0;          /* 退出闪烁状态 */
    /* 确保两灯都熄灭 */
    GPIO_SetBits(GPIOA, GPIO_Pin_12 | GPIO_Pin_15);
}
