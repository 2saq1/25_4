#ifndef KEY_H
#define KEY_H

#include "ti_msp_dl_config.h"

extern uint8_t key1_event;   // KEY1 按下(中断置1, main 处理后清0)
extern uint8_t key2_event;   // KEY2 按下
extern uint8_t key3_event;   // KEY3 按下(10ms扫描置1)

// 编码器 A 相脉冲, GPIO 中断里自增, motor.c 用它算里程
extern uint32_t counter_1_A;
extern uint32_t counter_2_A;

void key3_scan(void);        // KEY3 每10ms扫一次, 下降沿+30ms消抖

#endif