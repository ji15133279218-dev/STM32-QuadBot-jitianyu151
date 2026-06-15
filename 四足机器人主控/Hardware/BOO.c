/*
 * BOO 模块
 * 用于控制两路独立输出，主程序中将其作为电磁炮/发射机构相关控制使用。
 * 目前使用 PB14 和 PB15 两个GPIO输出，均为低电平有效。
 */

#include "stm32f10x.h"

/*
 * @brief  BOO模块初始化
 * @note   使能GPIOB时钟，并将 PB14 / PB15 配置为推挽输出
 *         初始状态置高电平，保证上电后默认关闭
 */
void BOO_Init(void)
{
	/* 使能GPIOB时钟 */
	RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOB, ENABLE);	
	
	/* 配置PB14和PB15为推挽输出 */
	GPIO_InitTypeDef GPIO_InitStructure;				
	
	GPIO_InitStructure.GPIO_Mode = GPIO_Mode_Out_PP;	
	GPIO_InitStructure.GPIO_Pin = GPIO_Pin_14| GPIO_Pin_15;				
	GPIO_InitStructure.GPIO_Speed = GPIO_Speed_50MHz;		
	
	GPIO_Init(GPIOB, &GPIO_InitStructure);		
	
	/* 上电默认关闭两路输出 */
	GPIO_SetBits(GPIOB,GPIO_Pin_14);
	GPIO_SetBits(GPIOB,GPIO_Pin_15);
	
}

/*
 * @brief  HW通道打开
 * @note   PB14 低电平有效
 */
void HW_ON(void)
{
	
GPIO_ResetBits(GPIOB,GPIO_Pin_14);
	
}

/*
 * @brief  HW通道关闭
 * @note   PB14 拉高后关闭输出
 */
void HW_OFF(void)
{
	
GPIO_SetBits(GPIOB,GPIO_Pin_14);

}

/*
 * @brief  BOO通道打开
 * @note   PB15 低电平有效
 */
void BOO_ON(void)
{
	
GPIO_ResetBits(GPIOB,GPIO_Pin_15);
	
}

/*
 * @brief  BOO通道关闭
 * @note   PB15 拉高后关闭输出
 */
void BOO_OFF(void)
{
	
GPIO_SetBits(GPIOB,GPIO_Pin_15);

}


