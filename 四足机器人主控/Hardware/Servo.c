/**
 * @file    Servo.c
 * @brief   10路舵机控制模块实现
 * @note    角度→占空比映射公式: Compare = Angle / 180 × 2000 + 500
 *          0°对应500(0.5ms), 180°对应2500(2.5ms), 符合标准舵机PWM信号
 */

#include "stm32f10x.h"
#include "PWM.h"

/**
 * @brief  舵机系统初始化
 * @note   依次初始化TIM2(4路)、TIM3(4路)、TIM1(2路)，共10路PWM输出
 */
void Servo_Init(void)
{
    PWM_Init();          /* TIM2, CH1~CH4, 舵机1~4 (髋关节) */
    PWM_Init_TIM3();     /* TIM3, CH1~CH4, 舵机5~8 (膝关节) */
    PWM4_Init();         /* TIM1, CH1+CH4, 舵机9~10 (云台)   */
}

/* ================================================================
   髋关节舵机 (TIM2 CH1~CH4, PA0~PA3)
   控制四条腿的前后摆动角度
   ================================================================ */

void Servo_SetAngle1(float Angle1)
{
    /* 角度→PWM占空比: 0°=500, 180°=2500 */
    PWM_SetCompare1(Angle1 / 180 * 2000 + 500);
}

void Servo_SetAngle2(float Angle2)
{
    PWM_SetCompare2(Angle2 / 180 * 2000 + 500);
}

void Servo_SetAngle3(float Angle3)
{
    PWM_SetCompare3(Angle3 / 180 * 2000 + 500);
}

void Servo_SetAngle4(float Angle4)
{
    PWM_SetCompare4(Angle4 / 180 * 2000 + 500);
}

/* ================================================================
   膝关节舵机 (TIM3 CH1~CH4, PA6/PA7/PB0/PB1)
   控制四条腿的上下抬放角度
   ================================================================ */

void Servo_SetAngle5(float Angle5)
{
    PWM_SetCompare1_TIM3(Angle5 / 180 * 2000 + 500);
}

void Servo_SetAngle6(float Angle6)
{
    PWM_SetCompare2_TIM3(Angle6 / 180 * 2000 + 500);
}

void Servo_SetAngle7(float Angle7)
{
    PWM_SetCompare3_TIM3(Angle7 / 180 * 2000 + 500);
}

void Servo_SetAngle8(float Angle8)
{
    PWM_SetCompare4_TIM3(Angle8 / 180 * 2000 + 500);
}

/* ================================================================
   云台舵机 (TIM1 CH1+CH4, PA8/PA11)
   高级定时器TIM1，需要额外使能MOE主输出
   ================================================================ */

void Servo_SetAngle9(float Angle9)
{
    PWM_SetCompare1_TIM1(Angle9 / 180 * 2000 + 500);
}

void Servo_SetAngle10(float Angle10)
{
    PWM_SetCompare4_TIM1(Angle10 / 180 * 2000 + 500);
}
