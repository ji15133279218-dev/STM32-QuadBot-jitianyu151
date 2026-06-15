#include "stm32f10x.h"  
#include "Delay.h"
#include "OLED.h"
#include "LED.h"
#include "PWM.h"
#include "BOO.h"
#include "Input.h"
#include "Servo.h"
#include "Serial.h"
#include "WS2812B.h"
#include <string.h>
#include <stdlib.h>
#include <stdio.h>            
#include <math.h>     

/**
  ******************************************************************************
  * 文件名   : main.c
  * 描    述 : 基于STM32的四足机器人主控程序
  * 作    者 : 纪天宇
  * 说    明 : 功能包括蓝牙控制、WS2812多色灯光、交替步态移动、多种机械动作、
  *           离地检测、红外线控制等。连续动作均采用“状态机 + 计数器”实现。
  ******************************************************************************
  * 硬件连接 :
  *   OLED          SCL--PB8    SDA--PB9
  *   HC05蓝牙模块   TX--PA10   RX--PA9
  *   四足舵机       PA0,PA1,PA2,PA3    PA6,PA7,PB0,PB1
  *   舵机云台       PA11 PA8
  *   WS2812灯      PB7
  *   红外传感器     PA5
  *   红外线发射     PB14
  *   电磁炮         PB15 (保留功能)
  ******************************************************************************
  */

// 串口外部声明
extern char Serial_RxPacket[64];  
extern uint8_t Serial_RxFlag;  

// MAGE指令相关（OLED图像切换），可以通过按键显示不同的像素图片
volatile uint8_t MAGE_State = 0;  // 0-初始，1-BiLi，2-DOUYIN，3-LiC
extern const unsigned char BiLi[];    // 128*64 BiLi图像数据
extern const unsigned char DOUYIN[];  // 128*64 DOUYIN图像数据
extern const unsigned char LiC[];     // 128*64 LiC图像数据

// 舵机角度变量（10个舵机，对应四足及云台）
volatile float Angle1 = 45.0f;	// 左一上
volatile float Angle2 = 135.0f;	// 右一上
volatile float Angle3 = 135.0f;	// 左二上
volatile float Angle4 = 45.0f;	// 右二上
volatile float Angle5 = 30.0f;	// 左一下
volatile float Angle6 = 150.0f;	// 右一下
volatile float Angle7 = 30.0f;	// 左二下
volatile float Angle8 = 150.0f;	// 右二下
volatile float Angle9 = 85.0f;	// 云台舵机1
volatile float Angle10 = 0.0f;	// 云台舵机2

// 动作状态标记
volatile uint8_t A4_State = 0;    // 0-展开，1-A4招手
volatile uint8_t A5_State = 0;    // 0-展开，1-A5抬腿

volatile uint8_t XNLED_State = 0; // 0-初始，1-已执行Flow灯效

// A3摇摆动作参数
volatile uint8_t ActionState = 0;   // 0-无动作，1-复位，2-左摆，3-复位，4-右摆
volatile uint16_t ActionDelayCnt = 0;  
const uint16_t ACTION_DELAY_TIME = 30;  // 单阶段时长
const float ServoSwingStep = 2.0f;      // 摇摆角度步长
const uint16_t ACTION_DELAY_TIME2 = 13;  // 运动阶段时长

//*****
// 云台舵机控制参数
volatile float ReceivedAngle9 = 100.0f;  // 目标角度
volatile float ReceivedAngle10 = 100.0f;  // 目标角度
const float MinServoStep = 0.5f;         // 最小调节步长
const float MaxServoStep = 8.0f;         // 最大调节步长
const float FastThreshold = 20.0f;       // 快速调节阈值（角度差≥20°）
const float SlowThreshold = 2.0f;        // 慢速调节阈值（角度差≤2°）

// 低优先级任务参数
uint8_t oledRefreshCnt = 0;            
const uint8_t OLED_REFRESH_INTERVAL = 8;  // OLED刷新间隔
uint16_t booOffCnt = 0;                   
volatile uint8_t LED_State = 0;           // 0-关，1/2-闪烁状态
volatile uint16_t LED_DelayCnt = 0;       // LED闪烁计数器
const uint16_t LED_DELAY_TIME = 12;       // 闪烁间隔

// 滑动动作参数（PA5触发）
volatile uint8_t Huadong_State = 0;  // 0-停止，1-递增，2-递减
volatile uint8_t Huadong_Step = 0;
const uint8_t MAX_STEP = 15;        // 总步数（0-15，对应0°-30°）
const uint8_t STEP_INTERVAL = 1;     // 步间间隔（1个主循环/步）
volatile uint8_t step_delay = 0;     // 步间延时计数器
volatile uint8_t huadong_release_flag = 0; 

// 统一复位函数：复位所有舵机、动作状态及外设
void ResetAll(void)
{	
	
	// 终止连续动作
    ActionState = 0;
    ActionDelayCnt = 0;
	
	
	//*****
    // 舵机复位到初始角度
    Angle1 = 45.0f; Angle2 = 135.0f; Angle3 = 135.0f; Angle4 = 45.0f;
    Angle5 = 30.0f;  Angle6 = 150.0f; Angle7 = 30.0f; Angle8 = 150.0f;
    Angle9 = 100.0f;
	Angle10 = 100.0f;
    ReceivedAngle9 = 85.0f;
	ReceivedAngle10 = 0.0f;
    
    
    
    // 复位动作状态标记
    A4_State = 0;
    A5_State = 0;
    XNLED_State = 0;
    MAGE_State = 0;
    
    // 外设复位
    BOO_OFF();
    All_LED_On(0, 0, 0);
    WS2812_Update();
    // OLED显示BiLi图像
    OLED_Clear();
    OLED_ShowImage(0, 0, 128, 64, Fuwei);
    OLED_Update();
}


// 滑动动作函数（PA5触发，5-8号舵机往复滑动）
void Huadong_Smooth(void)
{
    // 1-4号舵机固定角度
    Angle1 = 90.0f;
    Angle2 = 90.0f;
    Angle3 = 90.0f;
    Angle4 = 90.0f;
    Servo_SetAngle1(Angle1);
    Servo_SetAngle2(Angle2);
    Servo_SetAngle3(Angle3);
    Servo_SetAngle4(Angle4);

    // 步间延时控制
    step_delay++;
    if (step_delay < STEP_INTERVAL) return;
    step_delay = 0;

    // 滑动状态机
    switch(Huadong_State)
    {
        case 1:  // 递增（0°→30°，每步2°）
            Huadong_Step++;
            if (Huadong_Step >= MAX_STEP)
            {
                Huadong_Step = MAX_STEP;
                Huadong_State = 2;
            }
            break;
        case 2:  // 递减（30°→0°，每步2°）
            Huadong_Step--;
            if (Huadong_Step <= 0)
            {
                Huadong_Step = 0;
                Huadong_State = 1;
            }
            break;
        default:
            return;
    }

    // 计算5-8号舵机角度
    Angle5 = Huadong_Step * 2+30;  
    Angle7 = Huadong_Step * 2+30;
    Angle6 = 150 - (Huadong_Step * 2);
    Angle8 = 150 - (Huadong_Step * 2);

    // 更新5-8号舵机
    Servo_SetAngle5(Angle5);
    Servo_SetAngle6(Angle6);
    Servo_SetAngle7(Angle7);
    Servo_SetAngle8(Angle8);
}

// 解析串口指令中的角度值（支持简单数字或R1:/R2:格式）
float ParseAngleCommand(const char* packet) {
    char* endptr = NULL;
    float angle = strtof(packet, &endptr);
    
    // 简单的数字判断：如果能完整转换为0-180的数字，返回该值
    if (endptr != packet && *endptr == '\0' && angle >= 0.0f && angle <= 180.0f) {
        return angle;
    }
    return -1.0f; // 无效值
}


int main(void)
{
    // 模块初始化
    Servo_Init();		// 舵机初始化
    Serial_Init();		// 串口初始化
    Input_Init();		
    WS2812B_Init();		// WS2812B灯珠初始化
    BOO_Init();			// 电磁炮初始化
    OLED_Init();		// OLED初始化
    LED_Init();			// LED初始化
    LED_StartBlink();   // 启动LED自动闪烁

    ResetAll();  // 系统复位，初始化状态

    while (1)
    {	
        //舵机实时控制 
        Servo_SetAngle1((float)Angle1);			
        Servo_SetAngle2((float)Angle2);
        Servo_SetAngle3((float)Angle3);
        Servo_SetAngle4((float)Angle4);
        Servo_SetAngle5((float)Angle5);			
        Servo_SetAngle6((float)Angle6);
        Servo_SetAngle7((float)Angle7);
        Servo_SetAngle8((float)Angle8);
        Servo_SetAngle9((float)Angle9);
		Servo_SetAngle10((float)Angle10);	//*****

		//*****
        //串口指令处理
        if (Serial_RxFlag == 1)
        {
            
			float simpleAngle = ParseAngleCommand(Serial_RxPacket);
            if (simpleAngle >= 0) 
			{
                // 如果是简单数字，默认分配给舵机9（保持向后兼容）
                ReceivedAngle9 = simpleAngle;
                
            }
            else if (strstr(Serial_RxPacket, "R1:") != NULL || strstr(Serial_RxPacket, "R2:") != NULL) 
			{
                
                char* s1_ptr = strstr(Serial_RxPacket, "R1:");
                char* s2_ptr = strstr(Serial_RxPacket, "R2:");
                
                if (s1_ptr != NULL) 
				{
                    char* endptr;
                    float angle = strtof(s1_ptr + 3, &endptr);
                    if (endptr != s1_ptr + 3 && angle >= 0.0f && angle <= 180.0f) 
					{
                        ReceivedAngle9 = angle;
                        
                    }
                }
                
                if (s2_ptr != NULL) 
				{
                    char* endptr;
                    float angle = strtof(s2_ptr + 3, &endptr);
                    if (endptr != s2_ptr + 3 && angle >= 0.0f && angle <= 180.0f) 
					{
                        ReceivedAngle10 = angle;

                    }
                }
            }
            // 复位指令（REST）
            if (strncasecmp(Serial_RxPacket, "REST", 4) == 0)  
            {
                ResetAll();
            }
            // A1展开指令（站立）
            else if (strncasecmp(Serial_RxPacket, "A1", 2) == 0)  
            {
				OLED_Clear();
				OLED_ShowImage(0, 0, 128, 64, Zhanli);
				OLED_Update();
                ActionState = 0;
                Angle1 = 90.0f; Angle2 = 90.0f; Angle3 = 90.0f; Angle4 = 90.0f;
                Angle5 = 30.0f;   Angle6 = 150.0f; Angle7 = 30.0f; Angle8 = 150.0f;
                A4_State = 0; A5_State = 0;
            }
            // A2坐下指令
            else if (strncasecmp(Serial_RxPacket, "A2", 2) == 0)  
            {
				OLED_Clear();
				OLED_ShowImage(0, 0, 128, 64, Dunxia);
				OLED_Update();
                ActionState = 0;
                Angle1 = 90.0f; Angle2 = 90.0f; Angle3 = 90.0f; Angle4 = 90.0f;
                Angle5 = 20.0f;  Angle6 = 160.0f;  Angle7 = 140.0f; Angle8 = 40.0f;
                A4_State = 0; A5_State = 0;
            }
            //A3左右摇摆指令
            else if (strncasecmp(Serial_RxPacket, "A3", 2) == 0)  
            {
				OLED_Clear();
				OLED_ShowImage(0, 0, 128, 64, Yaobai);
				OLED_Update();
                Angle1 = 45.0f; Angle2 = 135.0f; Angle3 = 135.0f; Angle4 = 45.0f;
				ActionState = 1;
                ActionDelayCnt = 0;
                A4_State = 0; A5_State = 0;
            }
            // A4招手指令（循环切换）
            else if (strncasecmp(Serial_RxPacket, "A4", 2) == 0)  
            {
                ActionState = 0;
                if (A4_State == 0)//如果当前是展开状态，执行招手动作
                {
					OLED_Clear();
					OLED_ShowImage(0, 0, 128, 64, Zhaoshou);
					OLED_Update();
                    Angle1 = 100.0f; Angle2 = 90.0f; Angle3 = 90.0f; Angle4 = 45.0f;
                    Angle5 = 30.0f; Angle6 = 45.0f; Angle7 = 120.0f; Angle8 = 150.0f;
					ActionState = 21;//Angle6
					ActionDelayCnt = 0;
                    A4_State = 1;A5_State = 0;
                }
                else//如果当前是招手状态，复位到展开状态
                {
					OLED_Clear();
					OLED_ShowImage(0, 0, 128, 64, Fuwei);
					OLED_Update();
                    Angle1 = 90.0f; Angle2 = 90.0f; Angle3 = 90.0f; Angle4 = 90.0f;
                    Angle5 = 30.0f;   Angle6 = 150.0f; Angle7 = 30.0f; Angle8 = 150.0f;
                    A4_State = 0;
					ActionState = 0;
                }
            }
            //  A5抬腿指令（循环切换）
            else if (strncasecmp(Serial_RxPacket, "A5", 2) == 0)  
            {
                ActionState = 0;
                if (A5_State == 0)
                {
					OLED_Clear();
					OLED_ShowImage(0, 0, 128, 64,Taitui);
					OLED_Update();
                    Angle1 = 45.0f; Angle2 = 135.0f; Angle3 = 90.0f; Angle4 = 90.0f;
                    Angle5 = 30.0f;  Angle6 = 150.0f; Angle7 = 180.0f; Angle8 = 150.0f;
                    A5_State = 1;A4_State = 0;
                }
                else
                {
					OLED_Clear();
					OLED_ShowImage(0, 0, 128, 64, Fuwei);
					OLED_Update();
                    Angle1 = 90.0f; Angle2 = 90.0f; Angle3 = 90.0f; Angle4 = 90.0f;
                    Angle5 = 30.0f;   Angle6 = 150.0f; Angle7 = 30.0f; Angle8 = 150.0f;
                    A5_State = 0;
					ActionState = 0;
                }
            }
			//  S5左转指令
            else if (strncasecmp(Serial_RxPacket, "S5", 2) == 0)  
            {
                OLED_Clear();
				OLED_ShowImage(0, 0, 128, 64, Yaobai);
				OLED_Update();
                
				ActionState = 25;
                ActionDelayCnt = 0;
                A4_State = 0; A5_State = 0;
            }
			//  S6右转指令
            else if (strncasecmp(Serial_RxPacket, "S6", 2) == 0)  
            {
                OLED_Clear();
				OLED_ShowImage(0, 0, 128, 64, Yaobai);
				OLED_Update();
                 
				ActionState = 29;
                ActionDelayCnt = 0;
                A4_State = 0; A5_State = 0;
            }
			//  A7撒娇指令
            else if (strncasecmp(Serial_RxPacket, "A7", 2) == 0)  
            {
                OLED_Clear();
				OLED_ShowImage(0, 0, 128, 64, Yaobai);
				OLED_Update();
                 Angle5 = 120.0f; Angle6 = 60.0f; Angle7 = 120.0f; Angle8 = 60.0f;
				ActionState = 23;
                ActionDelayCnt = 0;
                A4_State = 0; A5_State = 0;
            }
			//  S3后退指令
			else if (strncasecmp(Serial_RxPacket, "S3", 2) == 0)  
            {
				OLED_Clear();
				OLED_ShowImage(0, 0, 128, 64, Houtui);
				OLED_Update();
                ActionState = 9;
                ActionDelayCnt = 0;
                A4_State = 0; A5_State = 0;
            }
			//  S4前进指令
			else if (strncasecmp(Serial_RxPacket, "S4", 2) == 0)  
            {
				OLED_Clear();
				OLED_ShowImage(0, 0, 128, 64, Qianjin);
				OLED_Update();
                ActionState = 5;
                ActionDelayCnt = 0;
                A4_State = 0; A5_State = 0;
            }
			//  S1右移指令
			else if (strncasecmp(Serial_RxPacket, "S1", 2) == 0)  
            {
				OLED_Clear();
				OLED_ShowImage(0, 0, 128, 64, Wink);
				OLED_Update();
                ActionState = 17;
                ActionDelayCnt = 0;
                A4_State = 0; A5_State = 0;
            }
			//  S2左移指令
			else if (strncasecmp(Serial_RxPacket, "S2", 2) == 0)  
            {
				OLED_Clear();
				OLED_ShowImage(0, 0, 128, 64, Zuoyi);
				OLED_Update();
                ActionState = 13;
                ActionDelayCnt = 0;
                A4_State = 0; A5_State = 0;
            }
            // 红外开启（HWON）
            else if (strncasecmp(Serial_RxPacket, "HWON", 4) == 0) 
            {
                HW_ON();
            }
            //  红外关闭（HWOFF）
            else if (strncasecmp(Serial_RxPacket, "HWOFF", 5) == 0) 
            {
                HW_OFF();
            }
            //  电磁炮+WS2812B提示（BOO）
            else if (strncasecmp(Serial_RxPacket, "BOO", 3) == 0) 
            {
                Color_Wipe(255, 20, 0, 50000);
                WS2812_Update();
                BOO_ON();
                booOffCnt = 16;
            }
            // XNLED灯效循环
            else if (strncasecmp(Serial_RxPacket, "XNLED", 5) == 0) 
            {
                if (XNLED_State == 0)
                {
                    FlowFrom10To9_AllOn(255, 20, 0, 60000);
                    WS2812_Update();
                    XNLED_State = 1;
                }
                else
                {
                    ColorFlowFrom10To9_LargeChange(80000);
                    WS2812_Update();
                    XNLED_State = 0;
                }
            }
            //  WS2812B全亮（ZMLEDON）
            else if (strncasecmp(Serial_RxPacket, "ZMLEDON", 7) == 0) 
            {
                All_LED_On(180, 180, 180);
                WS2812_Update();
            }
            //  WS2812B全灭（ZMLEDOFF）
            else if (strncasecmp(Serial_RxPacket, "ZMLEDOFF", 8) == 0) 
            {
                All_LED_On(0, 0, 0);
                WS2812_Update();
            }
            // 清空串口缓存及标志
            memset(Serial_RxPacket, 0, sizeof(Serial_RxPacket));
            Serial_RxFlag = 0;
        }
		
		//动作部分
		
		//A3摇摆动作执行 
        if (ActionState >0&&ActionState<5)
        {
            ActionDelayCnt++;
            switch(ActionState)
            {
                case 1:  // 复位到初始角度
                    if (Angle5 > 30.0f) Angle5 -= ServoSwingStep;
                    if (Angle7 > 30.0f) Angle7 -= ServoSwingStep;
                    if (Angle6 < 150.0f) Angle6 += ServoSwingStep;
                    if (Angle8 < 150.0f) Angle8 += ServoSwingStep;
                    if (ActionDelayCnt >= ACTION_DELAY_TIME)
                    {
                        ActionState = 2; ActionDelayCnt = 0;
                    }
                    break;
                case 2:  // 左摆（5/7号到40°）
                    if (Angle5 < 70.0f) Angle5 += ServoSwingStep;
                    if (Angle7 < 70.0f) Angle7 += ServoSwingStep;
                    if (ActionDelayCnt >= ACTION_DELAY_TIME)
                    {
                        ActionState = 3; ActionDelayCnt = 0;
                    }
                    break;
                case 3:  // 复位到初始角度
                    if (Angle5 > 30.0f) Angle5 -= ServoSwingStep;
                    if (Angle7 > 30.0f) Angle7 -= ServoSwingStep;
                    if (ActionDelayCnt >= ACTION_DELAY_TIME)
                    {
                        ActionState = 4; ActionDelayCnt = 0;
                    }
                    break;
                case 4:  // 右摆（6/8号到140°）
                    if (Angle6 > 110.0f) Angle6 -= ServoSwingStep;
                    if (Angle8 > 110.0f) Angle8 -= ServoSwingStep;
                    if (ActionDelayCnt >= ACTION_DELAY_TIME)
                    {
                        ActionState = 1; ActionDelayCnt = 0;
                    }
                    break;
                default:  // 异常复位
                    ActionState = 0; ActionDelayCnt = 0;
                    break;
            }
        }
		//A4招手部分，Angle6  0-45度
		if (ActionState >20&&ActionState<23)
        {
            ActionDelayCnt++;
            switch(ActionState)
            {
                case 21:  //抬手
                    if (Angle6 > 0.0f) Angle6 -= ServoSwingStep;//抬手
                    if (ActionDelayCnt >= ACTION_DELAY_TIME)
                    {
                        ActionState = 22; ActionDelayCnt = 0;
                    }
                    break;
                case 22:  //压手
                    if (Angle6 < 45.0f) Angle6 += ServoSwingStep;//压手
                    if (ActionDelayCnt >= ACTION_DELAY_TIME)
                    {
                        ActionState = 21; ActionDelayCnt = 0;
                    }
                    break;
                default:  // 异常复位
                    ActionState = 0; ActionDelayCnt = 0;
                    break;
            }
        }
		//A7撒娇动作执行 
        if (ActionState >22&&ActionState<25)
        {
            ActionDelayCnt++;
            switch(ActionState)
            {
                case 23:  //向中心
                    if (Angle1 > 45.0f) Angle1 -= ServoSwingStep;//150-45
                    if (Angle2 < 135.0f) Angle2 += ServoSwingStep;//60-135
                    if (Angle3 < 135.0f) Angle3 += ServoSwingStep;//60-135
                    if (Angle4 > 45.0f) Angle4 -= ServoSwingStep;//150-45
                    if (ActionDelayCnt >= ACTION_DELAY_TIME)
                    {
                        ActionState = 24; ActionDelayCnt = 0;
                    }
                    break;
                case 24:  // 向外
					if (Angle1 < 150.0f) Angle1 += ServoSwingStep;//45-150
                    if (Angle2 > 60.0f) Angle2 -= ServoSwingStep;//135-60
                    if (Angle3 > 60.0f) Angle3 -= ServoSwingStep;//135-60
                    if (Angle4 < 150.0f) Angle4 += ServoSwingStep;//45-150
                    if (ActionDelayCnt >= ACTION_DELAY_TIME)
                    {
                        ActionState = 23; ActionDelayCnt = 0;
                    }
                    break;
                default:  // 异常复位
                    ActionState = 0; ActionDelayCnt = 0;
                    break;
            }
        }
		
		//运动模块舵机参数；
		//前后移动基准角度 A1=75,A2=105,A3=105,A4=75
		//左右移动基准角度 A1=90,A2=90,A3=90,A4=90    //避免夹脑袋
		//移动幅度  25
		//移动速度  ServoSwingStep/ACTION_DELAY_TIME2
		//S4前进动作
        if (ActionState >=5&&ActionState<9)
        {
            ActionDelayCnt++;
            switch(ActionState)
            {
                case 5:  // 姿势1；对角线运动
					// 右前腿(2)和左后腿(3)向前，左前腿(1)和右后腿(4)向后
					// 向前脚抬起  
					if (Angle7 > 5.0f)   Angle7 -= ServoSwingStep; //向后脚内缩  
					if (Angle8 > 150.0f) Angle8 -= ServoSwingStep; //不动脚直立 
					if (Angle5 > 30.0f)  Angle5 -= ServoSwingStep; //不动脚直立   
					if (Angle6 > 125.0f) Angle6 -= ServoSwingStep; //向前脚抬起  
					
					if (ActionDelayCnt >= ACTION_DELAY_TIME2)
					{
						ActionState = 6; ActionDelayCnt = 0;
					}
					break;
				case 6:  // 姿势2：向前脚放下
					// 右前腿(2)和左后腿(3)向前，左前腿(1)和右后腿(4)向后
					
					if (Angle1 > 50.0f) Angle1 -= ServoSwingStep;    // 左前髋向后75-50
					if (Angle2 > 105.0f) Angle2 -= ServoSwingStep;   // 右前髋向前130-105
					if (Angle3 < 130.0f) Angle3 += ServoSwingStep;   // 左后髋向前105-130
					if (Angle4 < 75.0f) Angle4 += ServoSwingStep;    // 右后髋向后50-75
					
					if (ActionDelayCnt >= ACTION_DELAY_TIME2)
					{
						ActionState = 7; ActionDelayCnt = 0;
					}
					break;
                case 7:  // 姿势3：对角交换，另一组对角线支撑
					// 向前脚抬起
					if (Angle7 < 30.0f) Angle7 += ServoSwingStep;   // 左前膝放下（伸直）
					if (Angle8 < 175.0f) Angle8 += ServoSwingStep;    // 右前膝抬起（弯曲）
					if (Angle5 < 55.0f) Angle5 += ServoSwingStep;    // 左后膝抬起（弯曲）
					if (Angle6 < 150.0f) Angle6 += ServoSwingStep;   // 右后膝放下（伸直）
					
					if (ActionDelayCnt >= ACTION_DELAY_TIME2)
					{
						ActionState = 8; ActionDelayCnt = 0;
					}
					break;
                case 8:  // 姿势4：向前脚下放，准备回到姿势1
						
					// 左前腿(1)和右后腿(4)向前，右前腿(2)和左后腿(3)向后
					if (Angle1 < 75.0f) Angle1 += ServoSwingStep;   // 左前髋向前50-75
					if (Angle2 < 130.0f) Angle2 += ServoSwingStep;    // 右前髋向后105-130
					if (Angle3 > 105.0f) Angle3 -= ServoSwingStep;    // 左后髋向后130-105
					if (Angle4 > 50.0f) Angle4 -= ServoSwingStep;   // 右后髋向前75-50
				
					
					if (ActionDelayCnt >= ACTION_DELAY_TIME2)
					{
						ActionState = 5; ActionDelayCnt = 0;  // 循环回姿势1
					}
					break;	
                default:  // 异常复位
                    ActionState = 0; ActionDelayCnt = 0;
                    break;
            }
        }
		//S3后退动作
        if (ActionState >=9&&ActionState<13)
        {
            ActionDelayCnt++;
            switch(ActionState)
            {
                case 9:  // 姿势1：对角线支撑
//					
					
					// 支撑腿伸直（右前2和左后3），摆动腿抬起（左前1和右后4）
					if (Angle5 > 5.0f) Angle5 -= ServoSwingStep;    // 左前膝抬起（弯曲）
					if (Angle6 > 150.0f) Angle6 -= ServoSwingStep;   // 右前膝放下（伸直）
					if (Angle7 > 30.0f) Angle7 -= ServoSwingStep;   // 左后膝放下（伸直）
					if (Angle8 > 125.0f) Angle8 -= ServoSwingStep;    // 右后膝抬起（弯曲）
					
					if (ActionDelayCnt >= ACTION_DELAY_TIME2)
					{
						ActionState = 10; ActionDelayCnt = 0;
					}
					break;
				case 10:  // 姿势2：摆动腿下放，支撑腿保持
						
					// 右前腿(2)和左后腿(3)向前，左前腿(1)和右后腿(4)向后
					if (Angle1 > 50.0f) Angle1 -= ServoSwingStep;    // 左前髋向后75-50
					if (Angle2 > 105.0f) Angle2 -= ServoSwingStep;   // 右前髋向前130-105
					if (Angle3 < 130.0f) Angle3 += ServoSwingStep;   // 左后髋向前105-130
					if (Angle4 < 75.0f) Angle4 += ServoSwingStep;    // 右后髋向后50-75
				
//					
					
					if (ActionDelayCnt >= ACTION_DELAY_TIME2)
					{
						ActionState = 11; ActionDelayCnt = 0;
					}
					break;
                case 11:  // 姿势3：对角交换，另一组对角线支撑
//					
					
					// 支撑腿伸直（左前1和右后4），摆动腿抬起（右前2和左后3）
					if (Angle5 < 30.0f) Angle5 += ServoSwingStep;   // 左前膝放下（伸直）
					if (Angle6 < 175.0f) Angle6 += ServoSwingStep;    // 右前膝抬起（弯曲）
					if (Angle7 < 55.0f) Angle7 += ServoSwingStep;    // 左后膝抬起（弯曲）
					if (Angle8 < 150.0f) Angle8 += ServoSwingStep;   // 右后膝放下（伸直）
					
					if (ActionDelayCnt >= ACTION_DELAY_TIME2)
					{
						ActionState = 12; ActionDelayCnt = 0;
					}
					break;
                case 12:  // 姿势4：摆动腿下放，准备回到姿势1
					// 左前腿(1)和右后腿(4)向前，右前腿(2)和左后腿(3)向后
					if (Angle1 < 75.0f) Angle1 += ServoSwingStep;   // 左前髋向前50-75
					if (Angle2 < 130.0f) Angle2 += ServoSwingStep;    // 右前髋向后105-130
					if (Angle3 > 105.0f) Angle3 -= ServoSwingStep;    // 左后髋向后130-105
					if (Angle4 > 50.0f) Angle4 -= ServoSwingStep;   // 右后髋向前75-50
				
					// 髋关节保持姿势
					
//					
					
					if (ActionDelayCnt >= ACTION_DELAY_TIME2)
					{
						ActionState = 9; ActionDelayCnt = 0;  // 循环回姿势1
					}
					break;	
                default:  // 异常复位
                    ActionState = 0; ActionDelayCnt = 0;
                    break;
            }
        }
		//S2左移动作
        if (ActionState >=13&&ActionState<17)
        {
            ActionDelayCnt++;
            switch(ActionState)
            {
                case 13:  // 姿势1：对角线支撑
//										
					// 向前脚抬起
					if (Angle7 < 30.0f) Angle7 += ServoSwingStep;   // 左前膝放下（伸直）  //内
					if (Angle8 > 125.0f) Angle8 -= ServoSwingStep;    // 右前膝抬起（弯曲）
					if (Angle5 > 5.0f) Angle5 -= ServoSwingStep;    // 左后膝抬起（弯曲）  //内
					if (Angle6 < 150.0f) Angle6 += ServoSwingStep;   // 右后膝放下（伸直）  
					
					if (ActionDelayCnt >= ACTION_DELAY_TIME2)
					{
						ActionState = 14; ActionDelayCnt = 0;
					}
					break;
				case 14:  // 姿势2：向前脚放下
					// 右前腿(2)和左后腿(3)向左，左前腿(1)和右后腿(4)向左
					if (Angle1 < 115.0f) Angle1 += ServoSwingStep;    // 左前髋向右90-115
					if (Angle2 > 65.0f) Angle2 -= ServoSwingStep;   // 右前髋向左90-65
					if (Angle3 < 90.0f) Angle3 += ServoSwingStep;   // 左后髋向左65-90
					if (Angle4 > 90.0f) Angle4 -= ServoSwingStep;    // 右后髋向右115-90
//									
					if (ActionDelayCnt >= ACTION_DELAY_TIME2)
					{
						ActionState = 15; ActionDelayCnt = 0;
					}
					break;
                case 15:  // 姿势3：对角交换，另一组对角线支撑
//					
					if (Angle7 > 5.0f) Angle7 -= ServoSwingStep;    //内
					if (Angle8 < 150.0f) Angle8 += ServoSwingStep;  
					if (Angle5 < 30.0f) Angle5 += ServoSwingStep;   
					if (Angle6 > 125.0f) Angle6 -= ServoSwingStep; //抬   
										
					if (ActionDelayCnt >= ACTION_DELAY_TIME2)
					{
						ActionState = 16; ActionDelayCnt = 0;
					}
					break;
                case 16:  // 姿势4：向前脚下放，准备回到姿势1
					// 左前腿(1)和右后腿(4)向前，右前腿(2)和左后腿(3)向后
					if (Angle1 > 90.0f) Angle1 -= ServoSwingStep;   // 左前髋向左115-90
					if (Angle2 < 90.0f) Angle2 += ServoSwingStep;    // 右前髋向右65-90
					if (Angle3 > 65.0f) Angle3 -= ServoSwingStep;    // 左后髋向右90-65
					if (Angle4 < 115.0f) Angle4 += ServoSwingStep;   // 右后髋向左90-115
				
					if (ActionDelayCnt >= ACTION_DELAY_TIME2)
					{
						ActionState = 13; ActionDelayCnt = 0;  // 循环回姿势1
					}
					break;	
                default:  // 异常复位
                    ActionState = 0; ActionDelayCnt = 0;
                    break;
            }
        }
		//S1右移动作
        if (ActionState >=17&&ActionState<21)
        {
            ActionDelayCnt++;
            switch(ActionState)
            {
                case 17:  // 姿势1：对角线支撑
//					
					
					// 支撑腿伸直（右前2和左后3），摆动腿抬起（左前1和右后4）
					if (Angle5 < 55.0f) Angle5 += ServoSwingStep;    // 左前膝抬起（弯曲）//30-55
					if (Angle6 > 150.0f) Angle6 -= ServoSwingStep;   // 右前膝放下（伸直）//175-150
					if (Angle7 > 30.0f) Angle7 -= ServoSwingStep;   // 左后膝放下（伸直）55-30
					if (Angle8 < 175.0f) Angle8 += ServoSwingStep;    // 右后膝抬起（弯曲）150-175
					
					if (ActionDelayCnt >= ACTION_DELAY_TIME2)
					{
						ActionState = 18; ActionDelayCnt = 0;
					}
					break;
				case 18:  // 姿势2：摆动腿下放，支撑腿保持
					
					// 左前腿(1)和右后腿(4)向前，右前腿(2)和左后腿(3)向后
					if (Angle1 > 90.0f) Angle1 -= ServoSwingStep;   // 左前髋向左115-90
					if (Angle2 < 90.0f) Angle2 += ServoSwingStep;    // 右前髋向右65-90
					if (Angle3 > 65.0f) Angle3 -= ServoSwingStep;    // 左后髋向右90-65
					if (Angle4 < 115.0f) Angle4 += ServoSwingStep;   // 右后髋向左90-115
					
					
					if (ActionDelayCnt >= ACTION_DELAY_TIME2)
					{
						ActionState = 19; ActionDelayCnt = 0;
					}
					break;
                case 19:  // 姿势3：对角交换，另一组对角线支撑
//					
					
					// 支撑腿伸直（左前1和右后4），摆动腿抬起（右前2和左后3）
					if (Angle5 > 30.0f) Angle5 -= ServoSwingStep;   // 左前膝放下（伸直）
					if (Angle6 < 175.0f) Angle6 += ServoSwingStep;    // 右前膝抬起（弯曲）
					if (Angle7 < 55.0f) Angle7 += ServoSwingStep;    // 左后膝抬起（弯曲）
					if (Angle8 > 150.0f) Angle8 -= ServoSwingStep;   // 右后膝放下（伸直）
					
					if (ActionDelayCnt >= ACTION_DELAY_TIME2)
					{
						ActionState = 20; ActionDelayCnt = 0;
					}
					break;
                case 20:  // 姿势4：摆动腿下放，准备回到姿势1
					// 右前腿(2)和左后腿(3)向前，左前腿(1)和右后腿(4)向后
					if (Angle1 < 115.0f) Angle1 += ServoSwingStep;    // 左前髋向右90-115
					if (Angle2 > 65.0f) Angle2 -= ServoSwingStep;   // 右前髋向左90-65
					if (Angle3 < 90.0f) Angle3 += ServoSwingStep;   // 左后髋向左65-90
					if (Angle4 > 90.0f) Angle4 -= ServoSwingStep;    // 右后髋向右115-90
					// 髋关节保持姿势
					
					if (ActionDelayCnt >= ACTION_DELAY_TIME2)
					{
						ActionState = 17; ActionDelayCnt = 0;  // 循环回姿势1
					}
					break;	
                default:  // 异常复位
                    ActionState = 0; ActionDelayCnt = 0;
                    break;
            }
        }
		//S6左转动作执行 
        if (ActionState >28&&ActionState<33)
        {
            ActionDelayCnt++;
            switch(ActionState)
            {
                case 29:  // 姿势1：对角线支撑
//					
					
					// 支撑腿伸直（右前2和左后3），摆动腿抬起（左前1和右后4）
					if (Angle5 < 55.0f) Angle5 += ServoSwingStep;    // 左前膝抬起（弯曲）//30-55
					if (Angle6 < 150.0f) Angle6 += ServoSwingStep;   // 右前膝放下（伸直）//125-150
					if (Angle7 > 30.0f) Angle7  -= ServoSwingStep;   // 左后膝放下（伸直）55-30
					if (Angle8 > 125.0f) Angle8 -= ServoSwingStep;    // 右后膝抬起（弯曲）150-125
					
					if (ActionDelayCnt >= ACTION_DELAY_TIME2)
					{
						ActionState = 30; ActionDelayCnt = 0;
					}
					break;
				case 30:  // 姿势2：摆动腿下放，支撑腿保持
					// 右前腿(2)和左后腿(3)向前，左前腿(1)和右后腿(4)向后
					if (Angle1 > 77.0f) Angle1 -= ServoSwingStep;    // 左前髋向左103-77
					if (Angle2 < 103.0f) Angle2 += ServoSwingStep;   // 右前髋向左77-103
					if (Angle3 < 103.0f) Angle3 += ServoSwingStep;   // 左后髋向左77-103
					if (Angle4 > 77.0f) Angle4 -= ServoSwingStep;    // 右后髋向右103-77
														
					if (ActionDelayCnt >= ACTION_DELAY_TIME2)
					{
						ActionState = 31; ActionDelayCnt = 0;
					}
					break;
                case 31:  // 姿势3：对角交换，另一组对角线支撑
//					
					
					// 支撑腿伸直（左前1和右后4），摆动腿抬起（右前2和左后3）
					if (Angle5 > 30.0f) Angle5 -= ServoSwingStep;   // 左前膝放下（伸直）
					if (Angle6 > 125.0f) Angle6 -= ServoSwingStep;    // 右前膝抬起（弯曲）
					if (Angle7 < 55.0f) Angle7 += ServoSwingStep;    // 左后膝抬起（弯曲）
					if (Angle8 < 150.0f) Angle8 += ServoSwingStep;   // 右后膝放下（伸直）
					
					if (ActionDelayCnt >= ACTION_DELAY_TIME2)
					{
						ActionState = 32; ActionDelayCnt = 0;
					}
					break;
                case 32:  // 姿势4：摆动腿下放，准备回到姿势1
					// 左前腿(1)和右后腿(4)向前，右前腿(2)和左后腿(3)向后
					if (Angle1 < 103.0f) Angle1 += ServoSwingStep;   // 左前髋向左77-103
					if (Angle2 > 77.0f) Angle2 -= ServoSwingStep;    // 右前髋向右103-77
					if (Angle3 > 77.0f) Angle3 -= ServoSwingStep;    // 左后髋向右103-77
					if (Angle4 < 103.0f) Angle4 += ServoSwingStep;   // 右后髋向左77-103
					// 髋关节保持姿势
					
					
					
					if (ActionDelayCnt >= ACTION_DELAY_TIME2)
					{
						ActionState = 29; ActionDelayCnt = 0;  // 循环回姿势1
					}
					break;	
                default:  // 异常复位
                    ActionState = 0; ActionDelayCnt = 0;
                    break;
            
            }
        }
		//S5左转动作执行 
        if (ActionState >24&&ActionState<29)
        {
            ActionDelayCnt++;
            switch(ActionState)
            {
                case 25:  // 姿势1：对角线支撑
//					
					
					// 支撑腿伸直（右前2和左后3），摆动腿抬起（左前1和右后4）
					if (Angle5 < 55.0f) Angle5 += ServoSwingStep;    // 左前膝抬起（弯曲）//30-55
					if (Angle6 < 150.0f) Angle6 += ServoSwingStep;   // 右前膝放下（伸直）//125-150
					if (Angle7 > 30.0f) Angle7  -= ServoSwingStep;   // 左后膝放下（伸直）55-30
					if (Angle8 > 125.0f) Angle8 -= ServoSwingStep;    // 右后膝抬起（弯曲）150-125
					
					if (ActionDelayCnt >= ACTION_DELAY_TIME2)
					{
						ActionState = 26; ActionDelayCnt = 0;
					}
					break;
				case 26:  // 姿势2：摆动腿下放，支撑腿保持
					// 右前腿(2)和左后腿(3)向前，左前腿(1)和右后腿(4)向后
					if (Angle1 < 103.0f) Angle1 += ServoSwingStep;   // 左前髋向左77-103
					if (Angle2 > 77.0f) Angle2 -= ServoSwingStep;    // 右前髋向右103-77
					if (Angle3 > 77.0f) Angle3 -= ServoSwingStep;    // 左后髋向右103-77
					if (Angle4 < 103.0f) Angle4 += ServoSwingStep;   // 右后髋向左77-103
				
					
					
					if (ActionDelayCnt >= ACTION_DELAY_TIME2)
					{
						ActionState = 27; ActionDelayCnt = 0;
					}
					break;
                case 27:  // 姿势3：对角交换，另一组对角线支撑
//					
					
					// 支撑腿伸直（左前1和右后4），摆动腿抬起（右前2和左后3）
					if (Angle5 > 30.0f) Angle5 -= ServoSwingStep;   // 左前膝放下（伸直）
					if (Angle6 > 125.0f) Angle6 -= ServoSwingStep;    // 右前膝抬起（弯曲）
					if (Angle7 < 55.0f) Angle7 += ServoSwingStep;    // 左后膝抬起（弯曲）
					if (Angle8 < 150.0f) Angle8 += ServoSwingStep;   // 右后膝放下（伸直）
					
					if (ActionDelayCnt >= ACTION_DELAY_TIME2)
					{
						ActionState = 28; ActionDelayCnt = 0;
					}
					break;
                case 28:  // 姿势4：摆动腿下放，准备回到姿势1
					// 左前腿(1)和右后腿(4)向前，右前腿(2)和左后腿(3)向后
					if (Angle1 > 77.0f) Angle1 -= ServoSwingStep;    // 左前髋向左103-77
					if (Angle2 < 103.0f) Angle2 += ServoSwingStep;   // 右前髋向左77-103
					if (Angle3 < 103.0f) Angle3 += ServoSwingStep;   // 左后髋向左77-103
					if (Angle4 > 77.0f) Angle4 -= ServoSwingStep;    // 右后髋向右103-77
					// 髋关节保持姿势
					
					
					
					if (ActionDelayCnt >= ACTION_DELAY_TIME2)
					{
						ActionState = 25; ActionDelayCnt = 0;  // 循环回姿势1
					}
					break;	
                default:  // 异常复位
                    ActionState = 0; ActionDelayCnt = 0;
                    break;
            
            }
        }
		//*****
        //云台舵机1平滑调节 
        float diff1 = ReceivedAngle9 - Angle9;
        float absDiff1 = fabs(diff1);
        float servoStep1 = MinServoStep;

        if (absDiff1 >= FastThreshold) servoStep1 = MaxServoStep;
        else if (absDiff1 > SlowThreshold) {
            servoStep1 = MinServoStep + (MaxServoStep - MinServoStep) * 
                       (absDiff1 - SlowThreshold) / (FastThreshold - SlowThreshold);
        }

        if (diff1 > servoStep1) {
            Angle9 += servoStep1;
            if (Angle9 > 180.0f) Angle9 = 180.0f;
        }
        else if (diff1 < -servoStep1) {
            Angle9 -= servoStep1;
            if (Angle9 < 0.0f) Angle9 = 0.0f;
        }
        else if (absDiff1 > 0.1f) {
            Angle9 = ReceivedAngle9;
        }
		//云台舵机2平滑调节 
        float diff2 = ReceivedAngle10 - Angle10;
        float absDiff2 = fabs(diff2);
        float servoStep2 = MinServoStep;

        if (absDiff2 >= FastThreshold) servoStep2 = MaxServoStep;
        else if (absDiff2 > SlowThreshold) {
            servoStep2 = MinServoStep + (MaxServoStep - MinServoStep) * 
                       (absDiff2 - SlowThreshold) / (FastThreshold - SlowThreshold);
        }

        if (diff2 > servoStep2) {
            Angle10 += servoStep2;
            if (Angle10 > 180.0f) Angle10 = 180.0f;
        }
        else if (diff2 < -servoStep2) {
            Angle10 -= servoStep2;
            if (Angle10 < 0.0f) Angle10 = 0.0f;
        }
        else if (absDiff2 > 0.1f) {
            Angle10 = ReceivedAngle10;
        }

        
        // OLED定时刷新
        if (oledRefreshCnt >= OLED_REFRESH_INTERVAL)
        {
            OLED_Update();
            oledRefreshCnt = 0;
        }
        else oledRefreshCnt++;

        // 电磁炮自动关闭
        if (booOffCnt > 0)
        {
            booOffCnt--;
            if (booOffCnt == 0) BOO_OFF();
        }

        // LED非阻塞闪烁
        if (LED_State != 0)
        {
            LED_DelayCnt++;
            if (LED_DelayCnt >= LED_DELAY_TIME)
            {
                LED_DelayCnt = 0;
                if (LED_State == 1)
                {
                    GPIO_ResetBits(GPIOA, GPIO_Pin_12);
                    GPIO_SetBits(GPIOA, GPIO_Pin_15);
                    LED_State = 2;
                }
                else
                {
                    GPIO_SetBits(GPIOA, GPIO_Pin_12);
                    GPIO_ResetBits(GPIOA, GPIO_Pin_15);
                    LED_State = 1;
                }
            }
        }


        //滑动动作,也就是把机器人提起来执行动作逻辑
        if (GPIO_ReadInputDataBit(GPIOA, GPIO_Pin_5) == 1)//红外接收器检测到离地
        {
            if (Huadong_State == 0)
            {
				OLED_Clear();
				OLED_ShowImage(0, 0, 128, 64, Zhuaqi);
				OLED_Update();
                Huadong_State = 1;
                Huadong_Step = 0;
                step_delay = 0;
            }
            huadong_release_flag = 1;
        }
        else
        {
            if (huadong_release_flag == 1)
            {
				OLED_Clear();
				OLED_ShowImage(0, 0, 128, 64, Fuwei);
				OLED_Update();
                // 松开后复位到A1展开角度
                Angle1 = 90.0f; Angle2 = 90.0f; Angle3 = 90.0f; Angle4 = 90.0f;
                Angle5 = 30.0f;   Angle6 = 150.0f; Angle7 = 30.0f; Angle8 = 150.0f;
                // 更新舵机
                Servo_SetAngle1(Angle1); Servo_SetAngle2(Angle2);
                Servo_SetAngle3(Angle3); Servo_SetAngle4(Angle4);
                Servo_SetAngle5(Angle5); Servo_SetAngle6(Angle6);
                Servo_SetAngle7(Angle7); Servo_SetAngle8(Angle8);
                huadong_release_flag = 0;
            }
            Huadong_State = 0;
        }

        // 启动时调用滑动函数
        if (Huadong_State != 0)
        {
            Huadong_Smooth();
        }


        // 主循环周期（25ms）
        Delay_ms(25);
    }
}
