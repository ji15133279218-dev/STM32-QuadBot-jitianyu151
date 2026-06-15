#ifndef __OLED_DATA_H
#define __OLED_DATA_H

#include <stdint.h>

/*中文字符字节宽度*/
#define OLED_CHN_CHAR_WIDTH			3		//UTF-8编码格式给3，GB2312编码格式给2

/*字模基本单元*/
typedef struct 
{
	char Index[OLED_CHN_CHAR_WIDTH + 1];	//汉字索引
	uint8_t Data[32];						//字模数据
} ChineseCell_t;

/*ASCII字模数据声明*/
extern const uint8_t OLED_F8x16[][16];
extern const uint8_t OLED_F6x8[][6];

/*汉字字模数据声明*/
extern const ChineseCell_t OLED_CF16x16[];

/*图像数据声明*/
extern const uint8_t Diode[];
extern const uint8_t BiLi[];
extern  const uint8_t DOUYIN[];
extern const uint8_t LiC[] ;
extern const uint8_t Fuwei[];
extern const uint8_t Zhanli[];
extern const uint8_t Dunxia[];
extern const uint8_t Yaobai[];
extern const uint8_t Zhaoshou[];
extern const uint8_t Taitui[];
extern const uint8_t Zhuaqi[];
extern const uint8_t Wink[];
extern const uint8_t Qianjin[];
extern const uint8_t Zuoyi[];
extern const uint8_t Houtui[];
extern const uint8_t Zhoumei[];
/*按照上面的格式，在这个位置加入新的图像数据声明*/
//...

#endif


/*****************江协科技|版权所有****************/
/*****************jiangxiekeji.com*****************/
