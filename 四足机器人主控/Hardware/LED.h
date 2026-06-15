/**
 * @file    LED.h
 * @brief   状态指示灯模块头文件
 * @note    PA12: LED1 (绿色)
 *          PA15: LED2 (红色，复用JTDI，需禁用JTAG)
 *          支持交替闪烁 (Blink功能，由main循环中的状态机驱动)
 *          闪烁在main.c定时器20ms中断中更新 (通过LED_State状态机)
 */

#ifndef __LED_H
#define __LED_H

void LED_Init(void);                  /* 初始化LED引脚 (PA12/PA15推挽输出) */
void LED1_ON(void);                   /* LED1 (PA12) 亮 (低电平) */
void LED1_OFF(void);                  /* LED1 (PA12) 灭 (高电平) */
void LED2_ON(void);                   /* LED2 (PA15) 亮 (低电平) */
void LED2_OFF(void);                  /* LED2 (PA15) 灭 (高电平) */
void LED_StartBlink(void);            /* 启动LED交替闪烁 (设置LED_State=1) */
void LED_StopBlink(void);             /* 停止闪烁 (LED_State=0, 两灯全灭) */

#endif
