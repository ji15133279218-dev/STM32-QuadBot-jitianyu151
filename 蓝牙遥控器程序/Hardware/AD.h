#ifndef __AD_H
#define __AD_H

/**
  * 函    数：AD初始化
  * 说    明：初始化ADC1，配置PA0和PA1为模拟输入
  */
void AD_Init(void);

/**
  * 函    数：获取AD转换的值
  * 参    数：ADC_Channel 指定AD转换的通道（ADC_Channel_0→PA0, ADC_Channel_1→PA1）
  * 返 回 值：AD转换的值，范围0~4095（12位分辨率）
  */
uint16_t AD_GetValue(uint8_t ADC_Channel);

#endif
