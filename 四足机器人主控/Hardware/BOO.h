#ifndef __BOO_H
#define __BOO_H

/* BOO模块初始化: 配置两路GPIO输出 */
void BOO_Init(void);
/* HW通道关闭/打开 */
void HW_OFF(void);
/* HW通道打开/关闭 */
void HW_ON(void);
/* BOO通道关闭/打开 */
void BOO_OFF(void);
/* BOO通道打开/关闭 */
void BOO_ON(void);

#endif 

