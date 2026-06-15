#include "stm32f10x.h"                  // Device header
#include <stdio.h>
#include <stdarg.h>

/* 串口接收缓冲区与接收完成标志
 * 协议格式: @数据内容#*
 * 其中 '@' 为帧头, '#' 为数据结束标志, '*' 为帧尾标志
 */
char Serial_RxPacket[100];
uint8_t Serial_RxFlag;

/*
 * @brief  串口1初始化
 * @note   默认配置为 115200, 8N1, 开启RXNE接收中断
 *         PA9  -> USART1_TX (复用推挽输出)
 *         PA10 -> USART1_RX (上拉输入)
 */
void Serial_Init(void)
{
	/* 使能USART1和GPIOA时钟 */
	RCC_APB2PeriphClockCmd(RCC_APB2Periph_USART1, ENABLE);
	RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOA, ENABLE);
	
	/* 配置USART1_TX引脚 PA9 */
	GPIO_InitTypeDef GPIO_InitStructure;
	GPIO_InitStructure.GPIO_Mode = GPIO_Mode_AF_PP;
	GPIO_InitStructure.GPIO_Pin = GPIO_Pin_9;
	GPIO_InitStructure.GPIO_Speed = GPIO_Speed_50MHz;
	GPIO_Init(GPIOA, &GPIO_InitStructure);
	
	/* 配置USART1_RX引脚 PA10 */
	GPIO_InitStructure.GPIO_Mode = GPIO_Mode_IPU;
	GPIO_InitStructure.GPIO_Pin = GPIO_Pin_10;
	GPIO_InitStructure.GPIO_Speed = GPIO_Speed_50MHz;
	GPIO_Init(GPIOA, &GPIO_InitStructure);
	
	/* 配置USART1基本参数 */
	USART_InitTypeDef USART_InitStructure;
	USART_InitStructure.USART_BaudRate = 115200;
	USART_InitStructure.USART_HardwareFlowControl = USART_HardwareFlowControl_None;// 无硬件流控制
	USART_InitStructure.USART_Mode = USART_Mode_Tx | USART_Mode_Rx;
	USART_InitStructure.USART_Parity = USART_Parity_No;// 无奇偶校验
	USART_InitStructure.USART_StopBits = USART_StopBits_1;// 1位停止位
	USART_InitStructure.USART_WordLength = USART_WordLength_8b;// 8位数据位
	USART_Init(USART1, &USART_InitStructure);
	
	/* 开启接收非空中断 */
	USART_ITConfig(USART1, USART_IT_RXNE, ENABLE);
	
	/* 配置USART1中断优先级 */
	NVIC_PriorityGroupConfig(NVIC_PriorityGroup_2);
	
	NVIC_InitTypeDef NVIC_InitStructure;
	NVIC_InitStructure.NVIC_IRQChannel = USART1_IRQn;
	NVIC_InitStructure.NVIC_IRQChannelCmd = ENABLE;
	NVIC_InitStructure.NVIC_IRQChannelPreemptionPriority = 1;
	NVIC_InitStructure.NVIC_IRQChannelSubPriority = 1;
	NVIC_Init(&NVIC_InitStructure);
	
	/* 使能USART1 */
	USART_Cmd(USART1, ENABLE);
}

/*
 * @brief  发送1个字节
 * @param  Byte  待发送数据
 */
void Serial_SendByte(uint8_t Byte)
{
	USART_SendData(USART1, Byte);
	/* 等待发送数据寄存器空 */
	while (USART_GetFlagStatus(USART1, USART_FLAG_TXE) == RESET);
}

/*
 * @brief  按长度发送字节数组
 */
void Serial_SendArray(uint8_t *Array, uint16_t Length)
{
	uint16_t i;
	for (i = 0; i < Length; i ++)
	{
		Serial_SendByte(Array[i]);
	}
}

/*
 * @brief  发送C字符串
 */
void Serial_SendString(char *String)
{
	uint8_t i;
	for (i = 0; String[i] != '\0'; i ++)
	{
		Serial_SendByte(String[i]);
	}
}

/*
 * @brief  求X的Y次幂
 * @note   主要用于十进制数字拆位发送
 */
uint32_t Serial_Pow(uint32_t X, uint32_t Y)
{
	uint32_t Result = 1;
	while (Y --)
	{
		Result *= X;
	}
	return Result;
}

/*
 * @brief  发送指定长度的十进制数字，不足位前面补0
 */
void Serial_SendNumber(uint32_t Number, uint8_t Length)
{
	uint8_t i;
	for (i = 0; i < Length; i ++)
	{
		Serial_SendByte(Number / Serial_Pow(10, Length - i - 1) % 10 + '0');
	}
}

/* 将printf重定向到USART1 */
int fputc(int ch, FILE *f)
{
	Serial_SendByte(ch);
	return ch;
}

/*
 * @brief  以格式化字符串方式发送数据
 */
void Serial_Printf(char *format, ...)
{
	char String[100];
	va_list arg;
	va_start(arg, format);
	vsprintf(String, format, arg);
	va_end(arg);
	Serial_SendString(String);
}

/*
 * @brief  USART1接收中断服务函数
 * @note   使用简单状态机解析 @...#* 格式的数据帧
 *         RxState=0: 等待帧头 '@'
 *         RxState=1: 接收有效数据，直到遇到 '#'
 *         RxState=2: 等待帧尾 '*'
 */
void USART1_IRQHandler(void)
{
	static uint8_t RxState = 0;
	static uint8_t pRxPacket = 0;
	if (USART_GetITStatus(USART1, USART_IT_RXNE) == SET)
	{
		/* 读取当前收到的1个字节 */
		uint8_t RxData = USART_ReceiveData(USART1);
		
		if (RxState == 0)
		{
			/* 等待帧头 */
			if (RxData == '@' && Serial_RxFlag == 0)
			{
				RxState = 1;
				pRxPacket = 0;
			}
		}
		else if (RxState == 1)
		{
			/* 接收帧内容, '#' 表示数据结束 */
			if (RxData == '#')
			{
				RxState = 2;
			}
			else
			{
				Serial_RxPacket[pRxPacket] = RxData;
				pRxPacket ++;
			}
		}
		else if (RxState == 2)
		{
			/* 等待帧尾, 收到 '*' 后认为整帧有效 */
			if (RxData == '*')
			{
				RxState = 0;
				Serial_RxPacket[pRxPacket] = '\0';
				Serial_RxFlag = 1;
			}
		}
		
		/* 清除中断挂起位 */
		USART_ClearITPendingBit(USART1, USART_IT_RXNE);
	}
}
