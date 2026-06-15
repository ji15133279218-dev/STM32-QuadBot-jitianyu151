#include "stm32f10x.h"                  // Device header

/**
  * 函    数：AD初始化
  * 参    数：无
  * 返 回 值：无
  * 说    明：初始化ADC1，配置PA0和PA1为模拟输入通道
  *           用于采集两个云台电位器的电压值
  *           ADC时钟：72MHz / 6 = 12MHz
  *           工作模式：独立模式、单次转换、软件触发、右对齐
  */
void AD_Init(void)
{
	/*开启时钟*/
	RCC_APB2PeriphClockCmd(RCC_APB2Periph_ADC1, ENABLE);	//开启ADC1的时钟
	RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOA, ENABLE);	//开启GPIOA的时钟
	
	/*设置ADC时钟 72MHz / 6 = 12MHz（ADC最高14MHz）*/
	RCC_ADCCLKConfig(RCC_PCLK2_Div6);						//选择时钟6分频，ADCCLK = 72MHz / 6 = 12MHz
	
	/*GPIO初始化：PA0→ADC通道0, PA1→ADC通道1*/
	GPIO_InitTypeDef GPIO_InitStructure;
	GPIO_InitStructure.GPIO_Mode = GPIO_Mode_AIN;			//模拟输入模式
	GPIO_InitStructure.GPIO_Pin = GPIO_Pin_0 | GPIO_Pin_1;	//配置PA0和PA1为模拟输入引脚
	GPIO_InitStructure.GPIO_Speed = GPIO_Speed_50MHz;
	GPIO_Init(GPIOA, &GPIO_InitStructure);					//将PA0和PA1引脚初始化为模拟输入	

	/*ADC初始化*/
	ADC_InitTypeDef ADC_InitStructure;						//定义结构体变量
	ADC_InitStructure.ADC_Mode = ADC_Mode_Independent;		//模式：独立模式，ADC1单独工作
	ADC_InitStructure.ADC_DataAlign = ADC_DataAlign_Right;	//数据对齐：右对齐（低12位有效）
	ADC_InitStructure.ADC_ExternalTrigConv = ADC_ExternalTrigConv_None;	//外部触发：无，使用软件触发
	ADC_InitStructure.ADC_ContinuousConvMode = DISABLE;		//连续转换：关闭，每次只转换一次
	ADC_InitStructure.ADC_ScanConvMode = DISABLE;			//扫描模式：关闭（非扫描模式下通道数必须填1）
	ADC_InitStructure.ADC_NbrOfChannel = 2;					//规则组通道数量：2个（仅扫描模式有效）
	ADC_Init(ADC1, &ADC_InitStructure);						//将结构体变量交给ADC_Init，配置ADC1
	
	/*ADC使能*/
	ADC_Cmd(ADC1, ENABLE);									//使能ADC1，ADC开始运行
	
	/*ADC校准流程（固定流程，确保精度）*/
	ADC_ResetCalibration(ADC1);								//复位校准寄存器
	while (ADC_GetResetCalibrationStatus(ADC1) == SET);		//等待复位校准完成
	ADC_StartCalibration(ADC1);								//开始校准
	while (ADC_GetCalibrationStatus(ADC1) == SET);			//等待校准完成	                            
}

/**
  * 函    数：获取AD转换的值
  * 参    数：ADC_Channel 指定AD转换的通道，范围：ADC_Channel_0 或 ADC_Channel_1
  *           对应物理引脚：ADC_Channel_0→PA0, ADC_Channel_1→PA1
  * 返 回 值：AD转换的值，范围：0~4095（12位分辨率）
  * 说    明：每次调用前会重新配置目标通道，并加入短暂延时让采样电容充分放电，
  *           避免双通道交替采集时的串扰问题
  */
uint16_t AD_GetValue(uint8_t ADC_Channel)
{	
	uint16_t adcValue = 0;
	
	/*重要：每次读取前重新配置目标通道（解决双通道交替采集时的信号串扰）*/
	/*参数：ADC1, 通道号, 规则组序列位置=1, 采样时间=239.5个ADC时钟周期*/
    ADC_RegularChannelConfig(ADC1, ADC_Channel, 1, ADC_SampleTime_239Cycles5);
	
	/*短暂延时，让采样电容充分放电，避免前一通道的残余电压影响本次测量*/
	/*约几个微秒的延时（100次空循环≈几μs @72MHz）*/
    for(volatile int i = 0; i < 100; i++);
	
	/*软件触发AD转换一次*/
	ADC_SoftwareStartConvCmd(ADC1, ENABLE);					//软件触发AD转换一次
	while (ADC_GetFlagStatus(ADC1, ADC_FLAG_EOC) == RESET);	//等待EOC标志位，即等待AD转换结束
	adcValue = ADC_GetConversionValue(ADC1);                //读取转换结果（0~4095）
	
	/*再次短暂延时，为下一次转换做好准备*/
    for(volatile int i = 0; i < 50; i++);
    
    return adcValue;
}
