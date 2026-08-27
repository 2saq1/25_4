// key.c —— 按键和编码器
#include "key.h"

uint8_t key1_event = 0;
uint8_t key2_event = 0;
uint8_t key3_event = 0;

uint32_t counter_1_A = 0;   // 左轮编码器脉冲
uint32_t counter_2_A = 0;   // 右轮编码器脉冲

// KEY3 是 10ms 轮询的, 连续 3 次低电平(30ms)算按下, 松开后才能再触发
void key3_scan(void)
{
    static uint8_t last_stable = 1;   // 上次稳定电平: 1松开 0按下
    static uint16_t cnt = 0;
    uint8_t now = (DL_GPIO_readPins(KEY_KEY3_PORT, KEY_KEY3_PIN) & KEY_KEY3_PIN) ? 1 : 0;

    if(now != last_stable)
    {
        cnt++;
        if(cnt >= 3)
        {
            last_stable = now;
            cnt = 0;
            if(now == 0) key3_event = 1;   // 按下沿
        }
    }
    else
    {
        cnt = 0;
    }
}

// 这一个中断服务里塞了 GPIOA 和 GPIOB 两组:
// B 组有 KEY1/KEY2/右轮编码器, A 组只有左轮编码器
void GROUP1_IRQHandler()
{
    switch (DL_GPIO_getPendingInterrupt(GPIOB))
    {
    case KEY_KEY1_IIDX:      key1_event = 1;  break;
    case KEY_KEY2_IIDX:      key2_event = 1;  break;
    case DC_MOTOR_BA_IIDX:   counter_2_A ++;  break;
    default: break;
    }

    switch (DL_GPIO_getPendingInterrupt(GPIOA))
    {
    case DC_MOTOR_AA_IIDX:   counter_1_A ++;  break;
    default: break;
    }
}