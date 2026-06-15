/**
 * @file    PWM.h
 * @brief   三定时器PWM驱动模块头文件
 * @note    TIM2: 4路PWM (PA0~PA3) → 髋关节舵机1~4
 *          TIM3: 4路PWM (PA6/PA7/PB0/PB1) → 膝关节舵机5~8
 *          TIM1: 2路PWM (PA8/PA11) → 云台舵机9~10 (高级定时器，需MOE使能)
 */

#ifndef __PWM_H
#define __PWM_H

/* ==================== TIM2 (通用定时器) ==================== */
void PWM_Init(void);                         /* TIM2初始化, CH1~CH4, PA0~PA3 */
void PWM_SetCompare1(uint16_t Compare);      /* TIM2 CH1 占空比设置 */
void PWM_SetCompare2(uint16_t Compare);      /* TIM2 CH2 占空比设置 */
void PWM_SetCompare3(uint16_t Compare);      /* TIM2 CH3 占空比设置 */
void PWM_SetCompare4(uint16_t Compare);      /* TIM2 CH4 占空比设置 */

/* ==================== TIM3 (通用定时器) ==================== */
void PWM_Init_TIM3(void);                         /* TIM3初始化, CH1~CH4, PA6/PA7/PB0/PB1 */
void PWM_SetCompare1_TIM3(uint16_t Compare);      /* TIM3 CH1 占空比设置 */
void PWM_SetCompare2_TIM3(uint16_t Compare);      /* TIM3 CH2 占空比设置 */
void PWM_SetCompare3_TIM3(uint16_t Compare);      /* TIM3 CH3 占空比设置 */
void PWM_SetCompare4_TIM3(uint16_t Compare);      /* TIM3 CH4 占空比设置 */

/* ==================== TIM1 (高级定时器，云台) ==================== */
void PWM4_Init(void);                        /* TIM1初始化, CH1+CH4, PA8/PA11 (需MOE使能) */
void PWM_SetCompare1_TIM1(uint16_t Compare); /* TIM1 CH1 占空比设置 */
void PWM_SetCompare4_TIM1(uint16_t Compare); /* TIM1 CH4 占空比设置 */

#endif
