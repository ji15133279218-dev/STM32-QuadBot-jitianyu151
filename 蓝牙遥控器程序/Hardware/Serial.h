#ifndef __SERIAL_H
#define __SERIAL_H

#include <stdio.h>

/**
  * 接收数据包缓冲区
  * 协议格式：@数据#*   完整数据包内容在@和#之间的字符
  */
extern char Serial_RxPacket[100];

/**
  * 接收完成标志
  * 0 = 空闲/已处理  1 = 收到完整数据包待处理
  */
extern uint8_t Serial_RxFlag;

/**
  * 函    数：串口初始化
  * 说    明：初始化USART1，波特率115200，开启接收中断
  */
void Serial_Init(void);

/**
  * 函    数：发送一个字节
  * 参    数：Byte 要发送的字节
  */
void Serial_SendByte(uint8_t Byte);

/**
  * 函    数：发送字节数组
  * 参    数：Array 数组首地址, Length 字节数
  */
void Serial_SendArray(uint8_t *Array, uint16_t Length);

/**
  * 函    数：发送字符串
  * 参    数：String 字符串首地址
  */
void Serial_SendString(char *String);

/**
  * 函    数：计算幂运算
  * 参    数：X底数, Y指数
  * 返 回 值：X的Y次方
  */
uint32_t Serial_Pow(uint32_t X, uint32_t Y);

/**
  * 函    数：以ASCII数字形式发送数值
  * 参    数：Number 数值, Length 十进制位数
  */
void Serial_SendNumber(uint32_t Number, uint8_t Length);

/**
  * 函    数：重定向printf到串口（内部使用）
  * 说    明：标准C库fputc重定向，使printf输出到USART1
  */
int fputc(int ch, FILE *f);

/**
  * 函    数：格式化字符串发送
  * 参    数：format 格式化字符串, ... 可变参数
  * 说    明：类似printf，支持%d %s %f等格式化输出到串口
  */
void Serial_Printf(char *format, ...);

#endif
