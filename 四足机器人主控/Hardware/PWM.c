/*
 * @file    PWM.c
 * @brief   三定时器PWM驱动模块实现
 * @note    配置3个定时器作为舵机PWM信号源：
 *          TIM2 (通用): CH1~CH4, PA0~PA3 → 舵机1~4 (髋关节)
 *          TIM3 (通用): CH1~CH4, PA6/PA7/PB0/PB1 → 舵机5~8 (膝关节)
 *          TIM1 (高级): CH1+CH4, PA8/PA11 → 舵机9~10 (云台)
 *          所有定时器参数一致: ARR=19999(20ms周期), PSC=71(1MHz计数)
 *          PWM模式1, 高电平有效, 初始占空比0
 */

#include "stm32f10x.h"

/*
 * @brief  TIM2初始化 (舵机1~4, 髋关节)
 * @note   CH1:PA0, CH2:PA1, CH3:PA2, CH4:PA3
 *         ARR=19999(20ms周期), PSC=71(72MHz÷72=1MHz)
 *         计数范围 0~19999, 舵机脉宽 500~2500(0.5ms~2.5ms)
 */
void PWM_Init(void)
{
    /* 1. 开启时钟 */
    RCC_APB1PeriphClockCmd(RCC_APB1Periph_TIM2, ENABLE);           /* TIM2在APB1总线 */
    RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOA, ENABLE);          /* GPIOA时钟 */

    /* 2. GPIO初始化 (PA0~PA3 + PA6~PA7, 复用推挽输出) */
    GPIO_InitTypeDef GPIO_InitStructure;
    GPIO_InitStructure.GPIO_Mode = GPIO_Mode_AF_PP;                /* 复用推挽,由定时器控制 */
    GPIO_InitStructure.GPIO_Pin = GPIO_Pin_0 | GPIO_Pin_1 | GPIO_Pin_2 | GPIO_Pin_3 | GPIO_Pin_6 | GPIO_Pin_7;
    GPIO_InitStructure.GPIO_Speed = GPIO_Speed_50MHz;
    GPIO_Init(GPIOA, &GPIO_InitStructure);

    /* 3. 选择内部时钟源 */
    TIM_InternalClockConfig(TIM2);

    /* 4. 时基单元初始化 */
    TIM_TimeBaseInitTypeDef TIM_TimeBaseInitStructure;
    TIM_TimeBaseInitStructure.TIM_ClockDivision = TIM_CKD_DIV1;
    TIM_TimeBaseInitStructure.TIM_CounterMode = TIM_CounterMode_Up;  /* 向上计数 */
    TIM_TimeBaseInitStructure.TIM_Period = 20000 - 1;               /* ARR=19999, 20ms周期 */
    TIM_TimeBaseInitStructure.TIM_Prescaler = 72 - 1;               /* PSC=71, 1MHz (72MHz/72) */
    TIM_TimeBaseInitStructure.TIM_RepetitionCounter = 0;
    TIM_TimeBaseInit(TIM2, &TIM_TimeBaseInitStructure);

    /* 5. 输出比较初始化 (通道1~4, PWM模式1) */
    TIM_OCInitTypeDef TIM_OCInitStructure;
    TIM_OCStructInit(&TIM_OCInitStructure);                         /* 先填充默认值 */
    TIM_OCInitStructure.TIM_OCMode = TIM_OCMode_PWM1;              /* PWM模式1: CNT<CCR时高 */
    TIM_OCInitStructure.TIM_OCPolarity = TIM_OCPolarity_High;      /* 高电平有效 */
    TIM_OCInitStructure.TIM_OutputState = TIM_OutputState_Enable;  /* 输出使能 */
    TIM_OCInitStructure.TIM_Pulse = 0;                             /* 初始CCR=0,占空比0% */
    TIM_OC1Init(TIM2, &TIM_OCInitStructure);
    TIM_OC2Init(TIM2, &TIM_OCInitStructure);
    TIM_OC3Init(TIM2, &TIM_OCInitStructure);
    TIM_OC4Init(TIM2, &TIM_OCInitStructure);

    /* 6. 启动TIM2 */
    TIM_Cmd(TIM2, ENABLE);
}

/*
 * @brief  TIM2通道1占空比设置
 * @param  Compare: CCR值 (0~19999), 舵机常用500~2500
 */
void PWM_SetCompare1(uint16_t Compare) { TIM_SetCompare1(TIM2, Compare); }
void PWM_SetCompare2(uint16_t Compare) { TIM_SetCompare2(TIM2, Compare); }
void PWM_SetCompare3(uint16_t Compare) { TIM_SetCompare3(TIM2, Compare); }
void PWM_SetCompare4(uint16_t Compare) { TIM_SetCompare4(TIM2, Compare); }


/*
 * @brief  TIM3初始化 (舵机5~8, 膝关节)
 * @note   CH1:PA6, CH2:PA7, CH3:PB0, CH4:PB1
 *         参数与TIM2完全一致 (ARR=19999, PSC=71)
 */
void PWM_Init_TIM3(void)
{
    /* 1. 开启时钟 */
    RCC_APB1PeriphClockCmd(RCC_APB1Periph_TIM3, ENABLE);           /* TIM3在APB1总线 */
    RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOB, ENABLE);          /* GPIOB时钟(PB0/PB1) */

    /* 2. GPIO初始化 (PB0, PB1, 复用推挽输出) */
    GPIO_InitTypeDef GPIO_InitStructure;
    GPIO_InitStructure.GPIO_Mode = GPIO_Mode_AF_PP;
    GPIO_InitStructure.GPIO_Pin = GPIO_Pin_0 | GPIO_Pin_1;
    GPIO_InitStructure.GPIO_Speed = GPIO_Speed_50MHz;
    GPIO_Init(GPIOB, &GPIO_InitStructure);

    /* 3. 内部时钟源 */
    TIM_InternalClockConfig(TIM3);

    /* 4. 时基单元 (与TIM2参数一致) */
    TIM_TimeBaseInitTypeDef TIM_TimeBaseInitStructure;
    TIM_TimeBaseInitStructure.TIM_ClockDivision = TIM_CKD_DIV1;
    TIM_TimeBaseInitStructure.TIM_CounterMode = TIM_CounterMode_Up;
    TIM_TimeBaseInitStructure.TIM_Period = 20000 - 1;              /* 20ms周期 */
    TIM_TimeBaseInitStructure.TIM_Prescaler = 72 - 1;              /* 1MHz计数频率 */
    TIM_TimeBaseInitStructure.TIM_RepetitionCounter = 0;
    TIM_TimeBaseInit(TIM3, &TIM_TimeBaseInitStructure);

    /* 5. 输出比较 (CH1~CH4) */
    TIM_OCInitTypeDef TIM_OCInitStructure;
    TIM_OCStructInit(&TIM_OCInitStructure);
    TIM_OCInitStructure.TIM_OCMode = TIM_OCMode_PWM1;
    TIM_OCInitStructure.TIM_OCPolarity = TIM_OCPolarity_High;
    TIM_OCInitStructure.TIM_OutputState = TIM_OutputState_Enable;
    TIM_OCInitStructure.TIM_Pulse = 0;
    TIM_OC1Init(TIM3, &TIM_OCInitStructure);
    TIM_OC2Init(TIM3, &TIM_OCInitStructure);
    TIM_OC3Init(TIM3, &TIM_OCInitStructure);
    TIM_OC4Init(TIM3, &TIM_OCInitStructure);

    /* 6. 启动TIM3 */
    TIM_Cmd(TIM3, ENABLE);
}

/*
 * @brief  TIM3通道1~4占空比设置 (舵机5~8膝关节)
 */
void PWM_SetCompare1_TIM3(uint16_t Compare) { TIM_SetCompare1(TIM3, Compare); }
void PWM_SetCompare2_TIM3(uint16_t Compare) { TIM_SetCompare2(TIM3, Compare); }
void PWM_SetCompare3_TIM3(uint16_t Compare) { TIM_SetCompare3(TIM3, Compare); }
void PWM_SetCompare4_TIM3(uint16_t Compare) { TIM_SetCompare4(TIM3, Compare); }


/*
 * @brief  TIM1初始化 (舵机9~10, 云台)
 * @note   TIM1是高级定时器，需额外操作：
 *         - 使能AFIO时钟 (复用功能)
 *         - 调用TIM_CtrlPWMOutputs(TIM1, ENABLE) 使能主输出(MOE)
 *         - APB2总线 (不同于TIM2/TIM3在APB1)
 *         CH1:PA8, CH4:PA11
 */
void PWM4_Init(void)
{
    /* 1. 使能时钟 (TIM1在APB2总线) */
    RCC_APB2PeriphClockCmd(RCC_APB2Periph_TIM1, ENABLE);
    RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOA, ENABLE);
    RCC_APB2PeriphClockCmd(RCC_APB2Periph_AFIO, ENABLE);           /* 复用功能时钟 */

    /* 2. GPIO初始化 (PA8和PA11, 复用推挽输出) */
    GPIO_InitTypeDef GPIO_InitStructure;
    GPIO_InitStructure.GPIO_Mode = GPIO_Mode_AF_PP;
    GPIO_InitStructure.GPIO_Pin = GPIO_Pin_8 | GPIO_Pin_11;
    GPIO_InitStructure.GPIO_Speed = GPIO_Speed_50MHz;
    GPIO_Init(GPIOA, &GPIO_InitStructure);

    /* 3. 时基单元 (参数与TIM2/TIM3一致) */
    TIM_TimeBaseInitTypeDef TIM_TimeBaseInitStructure;
    TIM_TimeBaseInitStructure.TIM_ClockDivision = TIM_CKD_DIV1;
    TIM_TimeBaseInitStructure.TIM_CounterMode = TIM_CounterMode_Up;
    TIM_TimeBaseInitStructure.TIM_Period = 20000 - 1;              /* 20ms周期 */
    TIM_TimeBaseInitStructure.TIM_Prescaler = 72 - 1;              /* 1MHz计数频率 */
    TIM_TimeBaseInitStructure.TIM_RepetitionCounter = 0;           /* 高级定时器此项不用 */
    TIM_TimeBaseInit(TIM1, &TIM_TimeBaseInitStructure);

    /* 4. 输出比较 (通道1和4) */
    TIM_OCInitTypeDef TIM_OCInitStructure;
    TIM_OCStructInit(&TIM_OCInitStructure);
    TIM_OCInitStructure.TIM_OCMode = TIM_OCMode_PWM1;
    TIM_OCInitStructure.TIM_OCPolarity = TIM_OCPolarity_High;
    TIM_OCInitStructure.TIM_OutputState = TIM_OutputState_Enable;
    TIM_OCInitStructure.TIM_Pulse = 0;
    TIM_OC1Init(TIM1, &TIM_OCInitStructure);                        /* PA8 */
    TIM_OC4Init(TIM1, &TIM_OCInitStructure);                        /* PA11 */

    /* 5. 高级定时器特有：使能主输出 (MOE), 否则无PWM波形 */
    TIM_CtrlPWMOutputs(TIM1, ENABLE);

    /* 6. 启动TIM1 */
    TIM_Cmd(TIM1, ENABLE);
}

/*
 * @brief  TIM1通道1/4占空比设置 (云台舵机9/10)
 */
void PWM_SetCompare1_TIM1(uint16_t Compare) { TIM_SetCompare1(TIM1, Compare); }
void PWM_SetCompare4_TIM1(uint16_t Compare) { TIM_SetCompare4(TIM1, Compare); }
