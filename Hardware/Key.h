#ifndef __KEY_H__
#define __KEY_H__

#include "stm32f4xx.h"

#define KEY1_GPIO_Port	GPIOB			//A板用户按键接在PB2（手册1.7节）
#define KEY1_Pin		GPIO_Pin_2

/* 一键启动按键: 外接模块(5V上拉, 按下低电平/释放高电平), 信号接PH11(2026-12-10由PI7改)
   PH11在F427IIH6为FT(5V容忍); 该脚复用功能TIM5_CH2, 本工程TIM5只用CH1(PA0)驱动270°舵机,
   同端口PH6已用于蜂鸣器TIM12, PH11空闲。 */
#define KEY2_GPIO_Port	GPIOH
#define KEY2_Pin		GPIO_Pin_11

typedef struct
{
	BitAction Previous;					//上一次扫描到的电平
	BitAction Current;					//本次扫描到的电平
	BitAction Candidate;             //消抖候选电平
	uint8_t StableScans;              //连续相同扫描次数(10ms一次)

	GPIO_TypeDef *GPIO_Port;			//按键所在的GPIO端口
	uint16_t GPIO_Pin;					//按键的引脚号

	void (*ClickedCallback)(void);		//按键松开时触发的回调函数

} KeyHandle_TypeDef;

void Key_Init(KeyHandle_TypeDef *Handle);
void Key_Scan(KeyHandle_TypeDef *Handle);

#endif
