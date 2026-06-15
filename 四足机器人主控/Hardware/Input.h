/**
 * @file    Input.h
 * @brief   红外传感器输入模块头文件
 * @note    PA5: 红外传感器 (离地检测/抓取触发), 上拉输入
 *          PB5: 预留按键1 (上拉输入)
 *          PB13: 预留按键2 (上拉输入)
 */

#ifndef __INPUT_H
#define __INPUT_H

#include "stm32f10x.h"

void Input_Init(void);                  /* 初始化GPIO输入 (PA5/PB5/PB13) */
uint8_t Input_GetNum(void);              /* 获取PA5按键编号 (消抖后) */

#endif
