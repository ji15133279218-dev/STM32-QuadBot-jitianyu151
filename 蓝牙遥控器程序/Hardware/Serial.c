#include "stm32f10x.h"                  // Device header
#include <stdio.h>
#include <stdarg.h>

/**
  * 接收数据包缓冲区（100字节）
  * 协议格式：@数据#*  例如：@MSG#*
  * 开头标记@，结尾标记#*，中间为数据内容
  */
char Serial_RxPacket[100];

/**
  * 接收完成标志
  * 0 = 等待新数据包 / 数据已被处理
  * 1 = 收到完整数据包，等待主循环处理
  */
uint8_t Serial_RxFlag;

/**
  * 函    数：串口初始化
  * 参    数：无
  * 返 回 值：无
  * 说    明：初始化USART1（PA9→TX，PA10→RX）
  *           波特率：115200
  *           中断：开启接收中断（RXNE）
  *           中断优先级组2，抢占优先级1，响应优先级1
  */
void Serial_Init(void)
{
	RCC_APB2PeriphClockCmd(RCC_APB2Periph_USART1, ENABLE);	//开启USART1时钟
	RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOA, ENABLE);	//开启GPIOA时钟
	
	/*配置PA9为复用推挽输出（TX）*/
	GPIO_InitTypeDef GPIO_InitStructure;
	GPIO_InitStructure.GPIO_Mode = GPIO_Mode_AF_PP;			//复用推挽输出
	GPIO_InitStructure.GPIO_Pin = GPIO_Pin_9;				//PA9→USART1_TX
	GPIO_InitStructure.GPIO_Speed = GPIO_Speed_50MHz;
	GPIO_Init(GPIOA, &GPIO_InitStructure);
	
	/*配置PA10为上拉输入（RX）*/
	GPIO_InitStructure.GPIO_Mode = GPIO_Mode_IPU;			//上拉输入
	GPIO_InitStructure.GPIO_Pin = GPIO_Pin_10;				//PA10→USART1_RX
	GPIO_InitStructure.GPIO_Speed = GPIO_Speed_50MHz;
	GPIO_Init(GPIOA, &GPIO_InitStructure);
	
	/*配置USART参数*/
	USART_InitTypeDef USART_InitStructure;
	USART_InitStructure.USART_BaudRate = 115200;			//波特率115200
	USART_InitStructure.USART_HardwareFlowControl = USART_HardwareFlowControl_None;	//无硬件流控
	USART_InitStructure.USART_Mode = USART_Mode_Tx | USART_Mode_Rx;	//同时使能发送和接收
	USART_InitStructure.USART_Parity = USART_Parity_No;	//无校验
	USART_InitStructure.USART_StopBits = USART_StopBits_1;	//1位停止位
	USART_InitStructure.USART_WordLength = USART_WordLength_8b;	//8位数据位
	USART_Init(USART1, &USART_InitStructure);
	
	/*开启接收中断（RXNE：接收寄存器非空中断）*/
	USART_ITConfig(USART1, USART_IT_RXNE, ENABLE);
	
	/*配置NVIC中断优先级*/
	NVIC_PriorityGroupConfig(NVIC_PriorityGroup_2);			//设置优先级分组为2
	
	NVIC_InitTypeDef NVIC_InitStructure;
	NVIC_InitStructure.NVIC_IRQChannel = USART1_IRQn;		//中断通道：USART1
	NVIC_InitStructure.NVIC_IRQChannelCmd = ENABLE;			//使能中断
	NVIC_InitStructure.NVIC_IRQChannelPreemptionPriority = 1;	//抢占优先级1
	NVIC_InitStructure.NVIC_IRQChannelSubPriority = 1;			//响应优先级1
	NVIC_Init(&NVIC_InitStructure);
	
	/*使能USART1*/
	USART_Cmd(USART1, ENABLE);
}

/**
  * 函    数：发送一个字节
  * 参    数：Byte 要发送的字节数据
  * 返 回 值：无
  * 说    明：阻塞方式发送一个字节，等待发送完成寄存器（TXE）置位后返回
  */
void Serial_SendByte(uint8_t Byte)
{
	USART_SendData(USART1, Byte);							//将数据写入发送数据寄存器
	while (USART_GetFlagStatus(USART1, USART_FLAG_TXE) == RESET);	//等待发送完成
}

/**
  * 函    数：发送一个字节数组
  * 参    数：Array 要发送的数组首地址
  *           Length 要发送的字节数
  * 返 回 值：无
  * 说    明：循环调用Serial_SendByte发送数组中的每个字节
  */
void Serial_SendArray(uint8_t *Array, uint16_t Length)
{
	uint16_t i;
	for (i = 0; i < Length; i ++)
	{
		Serial_SendByte(Array[i]);
	}
}

/**
  * 函    数：发送字符串
  * 参    数：String 要发送的字符串（以'\0'结尾）
  * 返 回 值：无
  * 说    明：逐个发送字符串中的字符，直到遇到'\0'结束符
  */
void Serial_SendString(char *String)
{
	uint8_t i;
	for (i = 0; String[i] != '\0'; i ++)
	{
		Serial_SendByte(String[i]);
	}
}

/**
  * 函    数：计算X的Y次幂
  * 参    数：X 底数
  *           Y 指数
  * 返 回 值：X^Y的结果值
  * 说    明：用于数值发送时的各个十进制位提取（不支持幂运算的嵌入式环境）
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

/**
  * 函    数：以ASCII数字形式发送数值
  * 参    数：Number 要发送的无符号整数
  *           Length 十进制位数
  * 返 回 值：无
  * 说    明：例如Serial_SendNumber(123, 3)将发送ASCII字符'1','2','3'
  */
void Serial_SendNumber(uint32_t Number, uint8_t Length)
{
	uint8_t i;
	for (i = 0; i < Length; i ++)
	{
		/* 每次提取对应位的数字并转换为ASCII字符发送 */
		/* 如Number=123, Length=3时： */
		/*   i=0: 123 / 10^(2) % 10 + '0' = 1 + '0' = '1' */
		/*   i=1: 123 / 10^(1) % 10 + '0' = 2 + '0' = '2' */
		/*   i=2: 123 / 10^(0) % 10 + '0' = 3 + '0' = '3' */
		Serial_SendByte(Number / Serial_Pow(10, Length - i - 1) % 10 + '0');
	}
}

/**
  * 函    数：重定向fputc到USART1
  * 参    数：ch 要输出的字符
  *           f  文件指针（未使用）
  * 返 回 值：输出的字符
  * 说    明：重定向标准C库的fputc函数，使得printf输出到串口1
  *           此函数会被printf/putchar等内部调用
  */
int fputc(int ch, FILE *f)
{
	Serial_SendByte(ch);				//将printf的每个字符通过串口发送
	return ch;
}

/**
  * 函    数：格式化字符串通过串口发送
  * 参    数：format 格式化字符串（与printf相同格式）
  *           ... 可变参数列表
  * 返 回 值：无
  * 说    明：类似printf，支持%d %s %f等格式化输出到串口
  *           内部使用vsprintf格式化后调用Serial_SendString发送
  */
void Serial_Printf(char *format, ...)
{
	char String[100];					//格式化缓冲区（最大100字符）
	va_list arg;						//可变参数列表变量
	va_start(arg, format);				//初始化arg为format后的第一个参数
	vsprintf(String, format, arg);		//将格式化结果写入String缓冲区
	va_end(arg);						//清理va_list
	Serial_SendString(String);			//发送格式化后的字符串
}

/**
  * 函    数：USART1接收中断服务函数
  * 参    数：无
  * 返 回 值：无
  * 说    明：使用状态机解析数据包格式：@数据#*
  *           状态0：等待起始标记'@'（且上次数据已被处理Serial_RxFlag==0）
  *           状态1：接收数据，直到遇到'#'切换状态/遇到普通字符存入缓冲区
  *           状态2：等待结束标记'*'，收到后设置接收完成标志Serial_RxFlag=1
  *           协议特点：使用@...#*的包裹格式来做帧头帧尾同步
  */
void USART1_IRQHandler(void)
{
	static uint8_t RxState = 0;			//接收状态机：0=等待@, 1=接收数据, 2=等待*
	static uint8_t pRxPacket = 0;		//接收缓冲区的写入指针
	
	if (USART_GetITStatus(USART1, USART_IT_RXNE) == SET)	//检查RXNE中断标志
	{
		uint8_t RxData = USART_ReceiveData(USART1);		//读取接收到的数据（同时会自动清除RXNE）
		
		/*状态0：等待起始标记'@'*/
		if (RxState == 0)
		{
			if (RxData == '@' && Serial_RxFlag == 0)	//收到@且上次数据已处理
			{
				RxState = 1;							//切换到状态1
				pRxPacket = 0;							//复位缓冲区指针
			}
		}
		/*状态1：接收数据*/
		else if (RxState == 1)
		{
			if (RxData == '#')							//遇到#表示数据部分结束
			{
				RxState = 2;							//切换到状态2，等待*
			}
			else										//普通数据字符
			{
				Serial_RxPacket[pRxPacket] = RxData;	//存入缓冲区
				pRxPacket ++;							//指针后移
			}
		}
		/*状态2：等待结束标记'*'*/
		else if (RxState == 2)
		{
			if (RxData == '*')							//收到结束标记
			{
				RxState = 0;							//状态机归零
				Serial_RxPacket[pRxPacket] = '\0';		//添加字符串结束符
				Serial_RxFlag = 1;						//置位接收完成标志
			}
		}
		
		USART_ClearITPendingBit(USART1, USART_IT_RXNE);	//清除中断挂起位
	}
}
