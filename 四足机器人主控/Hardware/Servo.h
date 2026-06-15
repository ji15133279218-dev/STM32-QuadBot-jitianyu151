/**
 * @file    Servo.h
 * @brief   10路舵机控制模块头文件
 * @note    封装了PWM层的舵机角度控制接口，提供10个语义化函数
 *          舵机1~4: TIM2 CH1~CH4 (髋关节，PA0~PA3)
 *          舵机5~8: TIM3 CH1~CH4 (膝关节，PA6,PA7,PB0,PB1)
 *          舵机9~10: TIM1 CH1,CH4 (云台，PA8,PA11)
 */

#ifndef __SERVO_H
#define __SERVO_H

/* 舵机系统初始化，内部调用PWM_Init/PWM_Init_TIM3/PWM4_Init */
void Servo_Init(void);

/* === 髋关节舵机（上肢，控制腿部前后摆动）=== */
void Servo_SetAngle1(float Angle1);   /* 左前髋关节 */
void Servo_SetAngle2(float Angle2);   /* 右前髋关节 */
void Servo_SetAngle3(float Angle3);   /* 左后髋关节 */
void Servo_SetAngle4(float Angle4);   /* 右后髋关节 */

/* === 膝关节舵机（下肢，控制腿部上下抬放）=== */
void Servo_SetAngle5(float Angle5);   /* 左前膝关节 */
void Servo_SetAngle6(float Angle6);   /* 右前膝关节 */
void Servo_SetAngle7(float Angle7);   /* 左后膝关节 */
void Servo_SetAngle8(float Angle8);   /* 右后膝关节 */

/* === 云台舵机 === */
void Servo_SetAngle9(float Angle9);   /* 云台舵机1 (上下/俯仰) */
void Servo_SetAngle10(float Angle10); /* 云台舵机2 (左右/旋转) */

#endif
