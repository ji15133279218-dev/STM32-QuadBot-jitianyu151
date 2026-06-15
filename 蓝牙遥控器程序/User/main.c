#include "stm32f10x.h"                  // Device header
#include "OLED.h"
#include "Delay.h"
#include "Key.h"
#include "Serial.h"
#include "AD.h"
#include "string.h"
#include <stdio.h>
#include <math.h>

/**
  ******************************************************************************
  * 文件名   : main.c
  * 描    述 : 四足机器人蓝牙遥控器主程序
  * 作    者 : 纪天宇
  * 说    明 : 本程序以"状态机"为核心框架，以"多级菜单"为交互形式。
  *           通过全局状态变量记录系统运行阶段，结合按键输入触发页面切换。
  *           蓝牙指令通过USART1串口以 @指令#* 协议格式发送给四足机器人。
  *           纪天宇。
  ******************************************************************************
  * 硬件连接 :
  *   OLED          SCL → PB8    SDA → PB9
  *   HC05蓝牙模块   TX → PA10   RX → PA9
  *   可调电位器     OUT → PA0 (ADC通道0), OUT → PA1 (ADC通道1)
  *   菜单按键       PA3 (按键1), PA4 (按键2), PA5 (按键3), PA6 (按键4)
  *   菜单按键: PA3(下移) PA4(确认) PA5(返回) PA6(发送)
  ******************************************************************************
  * 按键功能定义 (8个按键):
  *   按键1(PA3): 光标下移 / 翻页
  *   按键2(PA4): 确认 / 进入子页面
  *   按键3(PA5): 返回 / 退出
  *   按键4(PA6): 发送当前指令
  *   按键5(PB0): 前进 / 右转 → 发送 @S4#* 或 @S6#*
  *   按键6(PB1): 后退 / 左转 → 发送 @S3#* 或 @S5#*
  *   按键7(PB10): 左移 → 发送 @S2#*
  *   按键8(PB11): 右移 → 发送 @S1#*
  ******************************************************************************
  * 蓝牙通信协议 : @指令#*
  *   例: @REST#* 复位, @A1#* 站立, @S4#* 前进, @R1:90.0#* 云台角度
  ******************************************************************************
  * ID: 纪天宇
  ******************************************************************************
  */

/*===========================================================================
 * 第一部分 : 系统状态与页面枚举定义
 *===========================================================================*/

/**
  * @brief  系统状态枚举
  * 描    述: 定义系统的两种运行阶段
  *   - SYSTEM_STARTUP: 启动画面状态（上电后显示Logo，等待按键确认进入主界面）
  *   - SYSTEM_RUNNING: 正常运行状态（进入主页面后可进行菜单操作）
  */
typedef enum {
    SYSTEM_STARTUP = 0,  // 启动画面状态（上电初始）
    SYSTEM_RUNNING       // 正常运行状态（进入主页面后）
} SystemState_t;

/**
  * @brief  页面枚举
  * 描    述: 定义遥控器的所有页面/菜单层级
  *   - PAGE_MAIN:           主页面（运动控制/指令控制/设备控制/系统信息）
  *   - PAGE_MOTION_CONTROL: 运动控制页面（前进/后退/左移/右移）
  *   - PAGE_COMMAND_CONTROL: 指令控制子页面（复位/站立/蹲下/摇摆/招手等）
  *   - PAGE_DEVICE_CONTROL:  设备控制子页面（云台/红外/电磁炮/蓄能灯/照明灯）
  *   - PAGE_PTZ_SUB:         云台子页面（AD采集电位器并发送角度）
  *   - PAGE_SYSTEM_INFO:     系统信息页面
  */
typedef enum {
    PAGE_MAIN = 0,         // 主页面
    PAGE_MOTION_CONTROL,   // 运动控制页面
    PAGE_COMMAND_CONTROL,  // 指令控制子页面
    PAGE_DEVICE_CONTROL,   // 设备控制子页面
    PAGE_PTZ_SUB,          // 云台子页面
    PAGE_SYSTEM_INFO       // 系统信息页面
} Page_t;

/**
  * @brief  子页面分页枚举
  * 描    述: 用于指令控制和设备控制子页面的多页切换
  *   - 指令控制有3页: SUBPAGE_1(复位/站立/蹲下), SUBPAGE_2(摇摆/招手/抬腿), SUBPAGE_3(中指/撒娇/抬腿)
  *   - 设备控制有2页: SUBPAGE_1(云台/红外/电磁炮), SUBPAGE_2(蓄能灯/照明灯/MAGE)
  */
typedef enum {
    SUBPAGE_1 = 0,  // 子页面第一页
    SUBPAGE_2 = 1,  // 子页面第二页
    SUBPAGE_3 = 2   // 子页面第三页（仅指令控制使用）
} SubPage_t;

/*===========================================================================
 * 第二部分 : 全局变量定义
 *===========================================================================*/

SystemState_t systemState = SYSTEM_STARTUP;  // 全局系统状态，初始为启动画面

// ── 设备状态变量 ──
uint8_t irState = 0;          // 红外模块状态: 0=关, 1=开（初始关闭）
uint8_t lightState = 0;       // 照明灯状态: 0=关, 1=开（初始关闭）
                              // 注: 在设备控制页通过按键4切换并发送开关指令

// ── 运动控制页面显示标记 ──
// -1 = 无S值显示 (初始状态)
//  0 = 显示S4 (前进/右转)  1 = 显示S3 (后退/左转)
//  2 = 显示S2 (左移)       3 = 显示S1 (右移)
int8_t currentShowS = -1;

// ── 页面状态变量 ──
Page_t currentPage = PAGE_MAIN;      // 当前显示的页面，初始为主页面
uint8_t cursorPos = 0;               // 当前页面的光标位置 (0/1/2/3)
uint8_t mainCursorPos = 0;           // 记录从主页面进入子页时的光标位置（用于返回时恢复）
uint8_t devCtrlCursorPos = 0;        // 记录从设备控制页进入云台子页时的光标位置
SubPage_t subPage = SUBPAGE_1;       // 子页面分页索引（指令控制3页/设备控制2页）
SubPage_t devCtrlSubPage = SUBPAGE_1; // 记录进入云台子页前的设备控制页分页

// ── 云台子页面AD处理相关变量 ──
uint16_t ADValue1;               // ADC通道0原始值 (PA0 → 云台舵机1)
uint16_t ADValue2;               // ADC通道1原始值 (PA1 → 云台舵机2)
uint16_t ADValueFiltered1;       // ADC通道0滤波后的值
uint16_t ADValueFiltered2;       // ADC通道1滤波后的值
float TargetAngle1;              // 计算后的目标角度1 (0~180°)
float TargetAngle2;              // 计算后的目标角度2 (0~180°)
float LastSentAngle1 = -1.0f;    // 上一次通过蓝牙发送的角度1（用于变化检测，-1表示强制首次发送）
float LastSentAngle2 = -1.0f;    // 上一次通过蓝牙发送的角度2
uint8_t showCnt = 0;             // OLED显示刷新计数器（每2次循环刷新一次显示）

/*===========================================================================
 * 第三部分 : 函数声明
 *===========================================================================*/
void ShowStartupScreen(void);        // 显示上电启动Logo画面
void ShowMainPage(void);             // 显示主页面（4个菜单选项）
void ShowMotionControlPage(void);    // 显示运动控制页面
void ShowCommandControlPage(void);   // 显示指令控制子页面
void ShowDeviceControlPage(void);    // 显示设备控制子页面
void ShowPTZSubPage(void);           // 显示云台子页面
void ShowSystemInfoPage(void);       // 显示系统信息页面
void ProcessKey(uint8_t keyNum);     // 按键处理逻辑（核心调度函数）
void ShowSubPage(Page_t page);       // 根据页面枚举调用对应的显示函数
uint16_t AD_Filter(uint16_t rawValue, uint8_t channel);  // AD一阶低通滤波
void Send_AngleIfNeeded1(float current);  // 舵机角度1发送判断（带死区）
void Send_AngleIfNeeded2(float current);  // 舵机角度2发送判断（带死区）
void PTZ_SubPage_Loop(void);         // 云台子页面核心循环逻辑

/*===========================================================================
 * 第四部分 : 页面显示函数
 *===========================================================================*/

/**
  * 函    数: ShowStartupScreen
  * 说    明: 上电启动Logo画面显示
  *           显示作者ID "纪天宇" 和 QUAD BOT 标识，等待按键按下后进入主菜单
  *           这是一个"花哨"的启动页面，纯视觉展示
  */
void ShowStartupScreen(void) {
    OLED_Clear();
    OLED_ShowChinese(40, 10, "纪天宇");
    OLED_ShowString(20, 32, "QUAD BOT", OLED_8X16);
    OLED_Update();
}

/**
  * 函    数: ShowMainPage
  * 说    明: 显示主页面，包含4个菜单选项：
  *           运动控制 / 指令控制 / 设备控制 / 系统信息
  *           使用"->"箭头指示当前光标位置
  */
void ShowMainPage() {
    OLED_Clear();
    
    // 显示四个菜单选项（每行16像素高度）
    OLED_ShowChinese(30, 0, "运动控制");
    OLED_ShowChinese(30, 16, "指令控制");
    OLED_ShowChinese(30, 32, "设备控制");
    OLED_ShowChinese(30, 48, "系统信息");
    
    // 根据cursorPos显示光标箭头（0~3分别对应4个选项）
    switch(cursorPos) {
        case 0: OLED_ShowString(0, 0, "->", OLED_8X16); break;
        case 1: OLED_ShowString(0, 16, "->", OLED_8X16); break;
        case 2: OLED_ShowString(0, 32, "->", OLED_8X16); break;
        case 3: OLED_ShowString(0, 48, "->", OLED_8X16); break;
    }
    
    OLED_Update();
}

/**
  * 函    数: ShowMotionControlPage
  * 说    明: 显示运动控制页面，支持前进(S4)/后退(S3)/左移(S2)/右移(S1)
  *           以及左转(S5)/右转(S6)
  *           框架已搭建，四足机器人侧需自行编写对应的动作执行程序
  *           当前仅显示最后操作的S值，避免屏幕同时显示多个S值造成混乱
  * 
  * 按键映射 (4按键菜单导航):
  *   按键5(PB0):  前进 → @S4#*
  *   按键6(PB1):  后退 → @S3#*
  *   按键7(PB10): 左移 → @S2#*
  *   按键8(PB11): 右移 → @S1#*
  *   按键4(PA6):  左转 → @S5#*
  *   按键1(PA3):  右转 → @S6#*
  */
void ShowMotionControlPage() {
    OLED_Clear();
    OLED_ShowChinese(28, 0, "运动控制");
    
    // 固定显示四个方向标签
    OLED_ShowChinese(0, 20, "前进:");
    OLED_ShowChinese(65, 20, "后退:");
    OLED_ShowChinese(0, 40, "左移:");
    OLED_ShowChinese(65, 40, "右移:");
    
    // 仅显示当前选中的S值（一次只显示一个，避免屏幕混乱）
    switch(currentShowS) {
        case 0: OLED_ShowString(30, 20, ":S4", OLED_8X16); break;  // 前进
        case 1: OLED_ShowString(95, 20, ":S3", OLED_8X16); break;  // 后退
        case 2: OLED_ShowString(30, 40, ":S2", OLED_8X16); break;  // 左移
        case 3: OLED_ShowString(95, 40, ":S1", OLED_8X16); break;  // 右移
        default: break;
    }
    
    OLED_Update();
}

/**
  * 函    数: ShowCommandControlPage
  * 说    明: 显示指令控制子页面，支持3页共9个动作指令
  *           第1页: ①复位(@REST)  ②站立(@A1)  ③蹲下(@A2)
  *           第2页: ④摇摆(@A3)  ⑤招手(@A4)  ⑥抬腿(@A5)
  *           第3页: ⑦旋转(@A6)  ⑧撒娇(@A7)  ⑨抬腿(@A8)
  *           光标循环经过3个选项后自动翻到下一页
  */
void ShowCommandControlPage() {
    OLED_Clear();
    OLED_ShowChinese(25, 0, "指令控制");
    OLED_ShowNum(90, 0, subPage + 1, 1, OLED_6X8);  // 显示当前页码 (1/2/3)
    
    // 根据当前分页显示对应的3个动作选项
    if (subPage == SUBPAGE_1) {
        OLED_ShowChinese(40, 16, "复位");
        OLED_ShowChinese(40, 32, "站立");
        OLED_ShowChinese(40, 48, "蹲下");
    }
    else if(subPage == SUBPAGE_2) {
        OLED_ShowChinese(40, 16, "摇摆");
        OLED_ShowChinese(40, 32, "招手");
        OLED_ShowChinese(40, 48, "抬腿");
    }
    else if(subPage == SUBPAGE_3) {
        OLED_ShowChinese(40, 16, "中指");
        OLED_ShowChinese(40, 32, "撒娇");
        OLED_ShowChinese(40, 48, "抬腿");
    }
    
    // 显示光标箭头（位置随cursorPos在16/32/48间变化）
    OLED_ShowString(0, 16 + cursorPos * 16, "->", OLED_8X16);
    OLED_Update();
}

/**
  * 函    数: ShowDeviceControlPage
  * 说    明: 显示设备控制子页面，支持2页共6个设备选项
  *           第1页: ①云台(@Angle9)  ②红外(@HWON/@HWOFF)  ③电磁炮(@BOO)
  *           第2页: ④蓄能灯(@XNLED)  ⑤照明灯(@ZMLEDON/@ZMLEDOFF)  ⑥MAGE
  *           红外和照明灯为开关型设备，通过状态变量irState/lightState跟踪
  */
void ShowDeviceControlPage() {
    OLED_Clear();
    OLED_ShowChinese(25, 0, "设备控制");
    OLED_ShowNum(90, 0, subPage + 1, 1, OLED_6X8);  // 显示当前页码 (1/2)
    
    // 根据当前分页显示3个设备选项
    if (subPage == SUBPAGE_1) {
        OLED_ShowChinese(40, 16, "云台");
        OLED_ShowChinese(40, 32, "红外");
        OLED_ShowChinese(35, 48, "电磁炮");
    } else {
        OLED_ShowChinese(35, 16, "蓄能灯");
        OLED_ShowChinese(35, 32, "照明灯");
        OLED_ShowString(35, 48, "MAGE", OLED_8X16);
    }
    
    // 显示光标箭头
    OLED_ShowString(0, 16 + cursorPos * 16, "->", OLED_8X16);
    OLED_Update();
}

/**
  * 函    数: ShowPTZSubPage
  * 说    明: 显示云台子页面初始化界面
  *           进入云台子页面时重置所有云台相关变量
  *           AD采集和角度显示由PTZ_SubPage_Loop()在main循环中独立处理
  *           参考: 舵机控制滤波函数可看作者前期舵机视频讲解
  */
void ShowPTZSubPage(void) {
    OLED_Clear();
    OLED_ShowChinese(5, 24, "云台角度：");  // 显示角度标签
    OLED_Update();
    
    // 初始化云台相关变量（进入子页面时重置状态）
    TargetAngle1 = 0;
    LastSentAngle1 = -1.0f;   // -1表示首次发送无变化阈值限制
    TargetAngle2 = 0;
    LastSentAngle2 = -1.0f;
    
    showCnt = 0;              // 复位OLED刷新计数器
}

/**
  * 函    数: ShowSystemInfoPage
  * 说    明: 显示系统信息页面
  *           展示作者ID "纪天宇"
  */
void ShowSystemInfoPage() {
    OLED_Clear();
    OLED_ShowChinese(28, 0, "系统信息");
    OLED_ShowString(48, 20, "ID:", OLED_8X16);
    OLED_ShowChinese(40, 40, "纪天宇");
    OLED_Update();
}

/*===========================================================================
 * 第五部分 : AD采集与滤波函数（云台控制用）
 *===========================================================================*/

/**
  * 函    数: AD_Filter
  * 参    数: rawValue AD采集的原始值 (0~4095)
  *           channel  通道编号 (0=通道0, 1=通道1)
  * 返 回 值: 滤波后的AD值
  * 说    明: 一阶低通滤波（加权平均滤波）
  *           公式: filtered = rawValue * 0.6 + filtered_old * 0.4
  *           作用: 降低ADC采集的随机波动，使角度变化更平滑
  *           每个通道有独立的静态滤波变量
  */
uint16_t AD_Filter(uint16_t rawValue, uint8_t channel) {
    static uint16_t filtered1 = 0;  // 通道1的历史滤波值
    static uint16_t filtered2 = 0;  // 通道2的历史滤波值
    float alpha = 0.6f;             // 加权系数（越大响应越快，越小越平滑）
    
    if (channel == 0) {
        filtered1 = (uint16_t)(rawValue * alpha + filtered1 * (1 - alpha));
        return filtered1;
    } else {
        filtered2 = (uint16_t)(rawValue * alpha + filtered2 * (1 - alpha));
        return filtered2;
    }
}

/**
  * 函    数: Send_AngleIfNeeded1
  * 参    数: current 当前计算的角度值（0~180°）
  * 说    明: 仅在角度变化超过0.5°或首次发送时通过蓝牙发送角度1指令
  *           发送格式: @R1:90.0#*  (R1表示舵机1, 后面跟角度值)
  *           "死区"设计避免微小波动导致频繁发送
  */
void Send_AngleIfNeeded1(float current) {
    // 变化超过0.5°或首次发送(LastSentAngle1<0)时发送
    if (fabs(current - LastSentAngle1) >= 0.5f || LastSentAngle1 < 0) {
        Serial_Printf("@R1:%.1f#*", current);  // 发送舵机1角度指令
        LastSentAngle1 = current;              // 更新上次发送值
    }
}

/**
  * 函    数: Send_AngleIfNeeded2
  * 参    数: current 当前计算的角度值（0~180°）
  * 说    明: 与Send_AngleIfNeeded1同理，对应舵机2
  *           发送格式: @R2:90.0#*  (R2表示舵机2)
  */
void Send_AngleIfNeeded2(float current) {
    if (fabs(current - LastSentAngle2) >= 0.5f || LastSentAngle2 < 0) {
        Serial_Printf("@R2:%.1f#*", current);  // 发送舵机2角度指令
        LastSentAngle2 = current;
    }
}

/**
  * 函    数: PTZ_SubPage_Loop
  * 说    明: 云台子页面核心循环逻辑
  *           每25ms执行一次，交替读取两个ADC通道：
  *           通道0(PA0)→舵机1角度, 通道1(PA1)→舵机2角度
  *           流程: AD采集 → 一阶滤波 → 转换为0-180° → 变化检测 → 蓝牙发送
  *           每2次循环（约50ms）刷新一次OLED显示
  *           交替读取设计避免了连续读取同一通道时的采样电容串扰问题
  */
void PTZ_SubPage_Loop(void) {
    
    static uint8_t readChannel = 0;  // 通道读取顺序控制（0→通道0, 1→通道1）
    
    // 交替读取两个通道，避免连续读取同一通道时的信号串扰
    if(readChannel == 0) {
        // ── 处理通道0（舵机1） ──
        ADValue1 = AD_GetValue(ADC_Channel_0);           // 读取PA0的ADC值
        ADValueFiltered1 = AD_Filter(ADValue1, 0);       // 一阶低通滤波
        TargetAngle1 = (float)ADValueFiltered1 / 4095 * 180; // 0~4095 → 0~180°
        Send_AngleIfNeeded1(TargetAngle1);               // 变化>0.5°时发送
        readChannel = 1;  // 下次读取通道1
    } else {
        // ── 处理通道1（舵机2） ──
        ADValue2 = AD_GetValue(ADC_Channel_1);           // 读取PA1的ADC值
        ADValueFiltered2 = AD_Filter(ADValue2, 1);       // 一阶低通滤波
        TargetAngle2 = (float)ADValueFiltered2 / 4095 * 180; // 0~4095 → 0~180°
        Send_AngleIfNeeded2(TargetAngle2);               // 变化>0.5°时发送
        readChannel = 0;  // 下次读取通道0
    }
    
    // 每2次循环（约50ms）刷新一次OLED显示（减少OLED闪烁）
    if (showCnt >= 2) {  
        OLED_ShowNum(85, 24, (uint16_t)TargetAngle1, 3, OLED_8X16); // 显示舵机1角度
        OLED_ShowNum(85, 45, (uint16_t)TargetAngle2, 3, OLED_8X16); // 显示舵机2角度
        OLED_Update();
        showCnt = 0;
    } else {
        showCnt++;
    }
    
    Delay_ms(25);  // 主循环间隔25ms（与main中的Delay_ms叠加，实际约35ms）
}

/*===========================================================================
 * 第六部分 : 按键处理函数（核心状态机调度）
 *===========================================================================*/

/**
  * 函    数: ProcessKey
  * 参    数: keyNum 按键编号 (1~8)，0表示无按键
  * 说    明: 核心按键处理函数，根据当前页面(currentPage)分发不同的按键逻辑
  *           这是整个程序的状态机核心，实现了多级菜单的导航和指令发送
  * 
  * 按键编号对照:
  *   按键1(PA3): 菜单——光标下移/翻页
  *   按键2(PA4): 菜单——确认/进入子页面
  *   按键3(PA5): 菜单——返回/退出
  *   按键4(PA6): 菜单——发送当前指令/左转
  *   按键5(PB0): 运动——前进/右转
  *   按键6(PB1): 运动——后退/左转
  *   按键7(PB10): 运动——左移
  *   按键8(PB11): 运动——右移
  */
void ProcessKey(uint8_t keyNum) {
    if (keyNum == 0) return;  // 无按键按下，直接返回
    
    // 启动画面状态下仅等待按键1（PA3）来确认进入主界面
    if (systemState == SYSTEM_STARTUP) {
        return;
    }
    
    // 根据当前页面分发不同的按键逻辑
    switch (currentPage) {
        
        /*─────────────────────────────────────────────────
         * 主页面 (PAGE_MAIN) 按键逻辑
         * 按键1: 光标下移（0→1→2→3→0循环）
         * 按键2: 确认进入当前光标对应的子页面
         *─────────────────────────────────────────────────*/
        case PAGE_MAIN:
            if (keyNum == 1) {  // 按键1：光标下移
                cursorPos = (cursorPos + 1) % 4;  // 0→1→2→3→0循环
                ShowMainPage();
            }
            else if (keyNum == 2) {  // 按键2：进入当前光标对应的子页面
                mainCursorPos = cursorPos;  // 记录主页面光标位置（用于返回恢复）
                // 根据光标位置切换到对应子页面
                switch(cursorPos) {
                    case 0: currentPage = PAGE_MOTION_CONTROL; break;
                    case 1: currentPage = PAGE_COMMAND_CONTROL; break;
                    case 2: currentPage = PAGE_DEVICE_CONTROL;  break;
                    case 3: currentPage = PAGE_SYSTEM_INFO;     break;
                }
                cursorPos = 0;       // 进入子页面后光标重置
                subPage = SUBPAGE_1; // 分页重置为第一页
                ShowSubPage(currentPage);
            }
            break;
            
        /*─────────────────────────────────────────────────
         * 运动控制页面 (PAGE_MOTION_CONTROL) 按键逻辑
         * 按键5: 前进 → @S4#*
         * 按键6: 后退 → @S3#*
         * 按键7: 左移 → @S2#*
         * 按键8: 右移 → @S1#*
         * 按键1: 右转 → @S6#*  按键4: 左转 → @S5#*
         * 按键3: 退出返回主页面
         *─────────────────────────────────────────────────*/
        case PAGE_MOTION_CONTROL:
            switch(keyNum) {
                case 1: // 按键1(PA3)：切换选中方向
                    currentShowS = (currentShowS + 1) % 4;
                    ShowMotionControlPage();
                    break;
                case 2: // 按键2(PA4)：发送选中方向的指令
                    switch (currentShowS) {
                        case 0: Serial_SendString("@S4#*"); break;
                        case 1: Serial_SendString("@S3#*"); break;
                        case 2: Serial_SendString("@S2#*"); break;
                        case 3: Serial_SendString("@S1#*"); break;
                    }
                    break;
                case 3: // 按键3(PA5)：退出返回主页面
                    currentShowS = -1;
                    currentPage = PAGE_MAIN;
                    cursorPos = mainCursorPos;
                    ShowMainPage();
                    break;
                case 4: // 按键4(PA6)：发送左转指令
                    Serial_SendString("@S5#*");
                    ShowMotionControlPage();
                    break;
            }
            break;
            
        /*─────────────────────────────────────────────────
         * 指令控制页面 (PAGE_COMMAND_CONTROL) 按键逻辑
         * 按键1: 光标下移（遍历3个选项后自动翻页）
         * 按键3: 退出返回主页面
         * 按键4: 发送当前光标对应的动作指令
         *─────────────────────────────────────────────────*/
        case PAGE_COMMAND_CONTROL:
            if (keyNum == 1) {  // 按键1：光标下移
                cursorPos = (cursorPos + 1) % 3;    // 3个选项循环
                if (cursorPos == 0) {                // 光标回到第0位时自动翻页
                    subPage = (SubPage_t)((subPage + 1) % 3);  // 3页循环
                }
                ShowCommandControlPage();
            }
            else if (keyNum == 2) { /* 预留：下一级菜单入口 */ }
            else if (keyNum == 3) {  // 按键3：退出
                currentPage = PAGE_MAIN;
                cursorPos = mainCursorPos;
                ShowMainPage();
            }
            else if (keyNum == 4) {  // 按键4：发送当前动作指令
                // 第1页: 复位/站立/蹲下
                if (subPage == SUBPAGE_1) {
                    switch(cursorPos) {
                        case 0: Serial_SendString("@REST#*"); break; // 复位
                        case 1: Serial_SendString("@A1#*");   break; // 站立
                        case 2: Serial_SendString("@A2#*");   break; // 蹲下
                    }
                } 
                // 第2页: 摇摆/招手/抬腿
                else if(subPage == SUBPAGE_2) {
                    switch(cursorPos) {
                        case 0: Serial_SendString("@A3#*"); break;   // 摇摆
                        case 1: Serial_SendString("@A4#*"); break;   // 招手
                        case 2: Serial_SendString("@A5#*"); break;   // 抬腿
                    }
                }
                // 第3页: 旋转/撒娇/抬腿
                else if(subPage == SUBPAGE_3) {
                    switch(cursorPos) {
                        case 0: Serial_SendString("@A6#*"); break;   // 旋转
                        case 1: Serial_SendString("@A7#*"); break;   // 撒娇
                        case 2: Serial_SendString("@A8#*"); break;   // 抬腿
                    }
                }
            }
            break;
            
        /*─────────────────────────────────────────────────
         * 设备控制页面 (PAGE_DEVICE_CONTROL) 按键逻辑
         * 按键1: 光标下移（遍历3个选项后翻页）
         * 按键2: 进入云台子页面（仅在光标指向云台时有效）
         * 按键3: 退出返回主页面
         * 按键4: 切换设备开关/发送设备指令
         *─────────────────────────────────────────────────*/
        case PAGE_DEVICE_CONTROL:
            if (keyNum == 1) {  // 按键1：光标下移
                cursorPos = (cursorPos + 1) % 3;    // 3个选项循环
                if (cursorPos == 0) {                // 光标回到第0位时翻页
                    subPage = (SubPage_t)((subPage + 1) % 2);  // 2页循环
                }
                ShowDeviceControlPage();
            }
            else if (keyNum == 2) {  // 按键2：进入云台子页面
                if (subPage == SUBPAGE_1 && cursorPos == 0) {  // 仅在第1页"云台"选项有效
                    devCtrlCursorPos = cursorPos;    // 记录当前光标位置
                    devCtrlSubPage = subPage;        // 记录当前分页
                    currentPage = PAGE_PTZ_SUB;      // 切换到云台子页面
                    ShowPTZSubPage();
                }
            }
            else if (keyNum == 3) {  // 按键3：退出
                currentPage = PAGE_MAIN;
                cursorPos = mainCursorPos;
                ShowMainPage();
            }
            else if (keyNum == 4) {  // 按键4：控制当前光标对应的设备
                // 第1页: 云台/红外/电磁炮
                if (subPage == SUBPAGE_1) {
                    switch(cursorPos) {
                        case 0: Serial_SendString("@Angle9#*"); break; // 云台指令
                        case 1:  // 红外模块：切换开关状态
                            if (irState == 0) {
                                Serial_SendString("@HWON#*");   // 开红外
                                irState = 1;
                            } else {
                                Serial_SendString("@HWOFF#*");  // 关红外
                                irState = 0;
                            }
                            break;
                        case 2: Serial_SendString("@BOO#*"); break;  // 电磁炮指令
                    }
                } 
                // 第2页: 蓄能灯/照明灯/MAGE
                else {
                    switch(cursorPos) {
                        case 0: Serial_SendString("@XNLED#*"); break;   // 蓄能灯指令
                        case 1:  // 照明灯：切换开关状态
                            if (lightState == 0) {
                                Serial_SendString("@ZMLEDON#*");  // 开照明灯
                                lightState = 1;
                            } else {
                                Serial_SendString("@ZMLEDOFF#*"); // 关照明灯
                                lightState = 0;
                            }
                            break;
                        case 2: Serial_SendString("@MAGE#*"); break;    // MAGE设备指令
                    }
                }
            }
            break;
            
        /*─────────────────────────────────────────────────
         * 云台子页面 (PAGE_PTZ_SUB) 按键逻辑
         * 按键3: 退出返回设备控制页面
         * AD采集和角度发送由PTZ_SubPage_Loop()在主循环中独立处理
         *─────────────────────────────────────────────────*/
        case PAGE_PTZ_SUB:
            if (keyNum == 3) {  // 按键3：退出
                currentPage = PAGE_DEVICE_CONTROL;     // 返回设备控制页
                cursorPos = devCtrlCursorPos;           // 恢复光标位置
                subPage = devCtrlSubPage;               // 恢复分页
                ShowDeviceControlPage();
            }
            break;
            
        /*─────────────────────────────────────────────────
         * 系统信息页面 (PAGE_SYSTEM_INFO) 按键逻辑
         * 按键3: 退出返回主页面
         *─────────────────────────────────────────────────*/
        case PAGE_SYSTEM_INFO:
            if (keyNum == 3) {  // 按键3：退出
                currentPage = PAGE_MAIN;
                cursorPos = mainCursorPos;
                ShowMainPage();
            }
            break;
    }
}

/*===========================================================================
 * 第七部分 : 辅助函数
 *===========================================================================*/

/**
  * 函    数: ShowSubPage
  * 参    数: page 要显示的页面枚举
  * 说    明: 根据页面枚举值调用对应的显示函数
  *           在页面切换时统一调用此函数进行显示刷新
  */
void ShowSubPage(Page_t page) {
    switch (page) {
        case PAGE_MOTION_CONTROL:  ShowMotionControlPage(); break;
        case PAGE_COMMAND_CONTROL: ShowCommandControlPage(); break;
        case PAGE_DEVICE_CONTROL:  ShowDeviceControlPage();  break;
        case PAGE_PTZ_SUB:         ShowPTZSubPage();         break;
        case PAGE_SYSTEM_INFO:     ShowSystemInfoPage();     break;
        default: break;
    }
}

/*===========================================================================
 * 第八部分 : 主函数
 *===========================================================================*/

/**
  * 函    数: main
  * 说    明: 程序入口主函数
  * 
  * 执行流程:
  *   1. 初始化所有外设: OLED, 按键, 串口, ADC
  *   2. 显示启动Logo画面并等待按键1(PA3)按下确认
  *   3. 按键确认后进入主页面，开始主循环
  *   4. 主循环每轮执行:
  *      a. 按键扫描 (Key_Scan)
  *      b. 获取按键编号 (Key_GetNum)
  *      c. 按键逻辑处理 (ProcessKey)
  *      d. 云台页面特殊处理 (PTZ_SubPage_Loop)
  *      e. 非云台页面延时10ms降低CPU占用
  * 
  * 设计特点:
  *   - 启动画面仅需按键1确认（响应PA3下降沿）
  *   - 菜单启动画面为纯视觉展示，可自定义内容
  *   - 主循环采用非阻塞轮询，无RTOS依赖
  *   - 云台子页面有独立的25ms循环周期
  */
int main(void) {
    
    /*────────── 外设初始化 ──────────*/
    OLED_Init();       // OLED显示屏初始化 (I2C, PB8/SCL, PB9/SDA)
    Key_Init();        // 按键初始化 (PA3~PA6上拉输入)
    Serial_Init();     // 串口初始化 (USART1, 115200, PA9/TX, PA10/RX)
    AD_Init();         // ADC初始化 (ADC1, PA0/通道0, PA1/通道1)
    
    /*────────── 启动画面 ──────────*/
    ShowStartupScreen();          // 显示Logo和作者信息
    systemState = SYSTEM_STARTUP; // 设置系统状态为启动画面
    
    // 等待按键1(PA3)按下确认，进入主界面
    // 按下后显示主页面并进入正常运行状态
    while (systemState == SYSTEM_STARTUP) {
     
        if (GPIO_ReadInputDataBit(GPIOA, GPIO_Pin_3) == 0) {  // 检测PA3低电平（按键按下）
            Delay_ms(20);                                      // 消抖延时20ms
            if (GPIO_ReadInputDataBit(GPIOA, GPIO_Pin_3) == 0) { // 再次确认按键状态
               
                systemState = SYSTEM_RUNNING;  // 切换为运行状态
                currentPage = PAGE_MAIN;       // 默认进入主页面
                cursorPos = 0;                 // 光标指向第一个选项
                ShowMainPage();                // 显示主页面
            
                while (GPIO_ReadInputDataBit(GPIOA, GPIO_Pin_3) == 0); // 等待按键释放
                break;
            }
        }
        Delay_ms(10);  // 启动画面等待时的轮询间隔
    }
    
    /*────────── 主循环 ──────────*/
    while (1) {
        Key_Scan();                  // 按键扫描（非阻塞，检测4个按键状态）
        uint8_t keyNum = Key_GetNum(); // 获取当前按下的按键编号（0表示无按键）
        ProcessKey(keyNum);          // 处理按键逻辑（核心状态机调度）
        
        // 仅在云台子页面时，执行AD采集和角度发送逻辑
        // 云台页面有独立的循环节奏（25ms），避免占用主循环时间
        if (currentPage == PAGE_PTZ_SUB) {
            PTZ_SubPage_Loop();      // 云台AD采集→滤波→角度转换→蓝牙发送→OLED刷新
        } else {
            Delay_ms(10);            // 非云台页面延时10ms，降低CPU占用率
        }
    }
}
