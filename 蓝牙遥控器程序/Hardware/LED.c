#include "stm32f10x.h"                  // Device header

/**
  * 函    数：LED初始化
  * 参    数：无
  * 返 回 值：无
  * 说    明：初始化PA1和PA2为推挽输出，分别对应LED1和LED2
  *           初始化后LED默认熄灭（高电平灭，低电平亮）
  *           引脚连接：PA1→LED1, PA2→LED2
  */
void LED_Init(void)
{
	/*开启GPIOA时钟*/
	RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOA, ENABLE);
	
	/*将PA1和PA2初始化为推挽输出模式*/
	GPIO_InitTypeDef GPIO_InitStructure;
	GPIO_InitStructure.GPIO_Mode = GPIO_Mode_Out_PP;		//推挽输出
	GPIO_InitStructure.GPIO_Pin = GPIO_Pin_1 | GPIO_Pin_2;	//PA1和PA2
	GPIO_InitStructure.GPIO_Speed = GPIO_Speed_50MHz;
	GPIO_Init(GPIOA, &GPIO_InitStructure);
	
	/*初始化后默认置高电平，LED熄灭（低电平驱动）*/
	GPIO_SetBits(GPIOA, GPIO_Pin_1 | GPIO_Pin_2);
}

/**
  * 函    数：点亮LED1
  * 参    数：无
  * 返 回 值：无
  * 说    明：PA1输出低电平，LED1亮起
  */
void LED1_ON(void)
{
	GPIO_ResetBits(GPIOA, GPIO_Pin_1);	//PA1拉低，LED1点亮
}

/**
  * 函    数：熄灭LED1
  * 参    数：无
  * 返 回 值：无
  * 说    明：PA1输出高电平，LED1熄灭
  */
void LED1_OFF(void)
{
	GPIO_SetBits(GPIOA, GPIO_Pin_1);	//PA1拉高，LED1熄灭
}

/**
  * 函    数：翻转LED1状态
  * 参    数：无
  * 返 回 值：无
  * 说    明：读取PA1当前输出电平并翻转（亮→灭 / 灭→亮）
  */
void LED1_Turn(void)
{
	if (GPIO_ReadOutputDataBit(GPIOA, GPIO_Pin_1) == 0)	//当前为低电平（亮）
	{
		GPIO_SetBits(GPIOA, GPIO_Pin_1);		//翻转为高电平（灭）
	}
	else												//当前为高电平（灭）
	{
		GPIO_ResetBits(GPIOA, GPIO_Pin_1);		//翻转为低电平（亮）
	}
}

/**
  * 函    数：点亮LED2
  * 参    数：无
  * 返 回 值：无
  * 说    明：PA2输出低电平，LED2亮起
  */
void LED2_ON(void)
{
	GPIO_ResetBits(GPIOA, GPIO_Pin_2);	//PA2拉低，LED2点亮
}

/**
  * 函    数：熄灭LED2
  * 参    数：无
  * 返 回 值：无
  * 说    明：PA2输出高电平，LED2熄灭
  */
void LED2_OFF(void)
{
	GPIO_SetBits(GPIOA, GPIO_Pin_2);	//PA2拉高，LED2熄灭
}

/**
  * 函    数：翻转LED2状态
  * 参    数：无
  * 返 回 值：无
  * 说    明：读取PA2当前输出电平并翻转（亮→灭 / 灭→亮）
  */
void LED2_Turn(void)
{
	if (GPIO_ReadOutputDataBit(GPIOA, GPIO_Pin_2) == 0)	//当前为低电平（亮）
	{
		GPIO_SetBits(GPIOA, GPIO_Pin_2);		//翻转为高电平（灭）
	}
	else												//当前为高电平（灭）
	{
		GPIO_ResetBits(GPIOA, GPIO_Pin_2);		//翻转为低电平（亮）
	}
}
