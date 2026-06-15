#ifndef __LED_H
#define __LED_H

/**
  * 函    数：LED初始化
  * 说    明：初始化PA1和PA2为推挽输出，分别对应LED1和LED2
  */
void LED_Init(void);

/**
  * 函    数：点亮LED1
  * 说    明：PA1输出低电平，LED1亮起
  */
void LED1_ON(void);

/**
  * 函    数：熄灭LED1
  * 说    明：PA1输出高电平，LED1熄灭
  */
void LED1_OFF(void);

/**
  * 函    数：翻转LED1状态
  * 说    明：亮↔灭切换
  */
void LED1_Turn(void);

/**
  * 函    数：点亮LED2
  * 说    明：PA2输出低电平，LED2亮起
  */
void LED2_ON(void);

/**
  * 函    数：熄灭LED2
  * 说    明：PA2输出高电平，LED2熄灭
  */
void LED2_OFF(void);

/**
  * 函    数：翻转LED2状态
  * 说    明：亮↔灭切换
  */
void LED2_Turn(void);

#endif
