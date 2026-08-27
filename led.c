#include "led.h"

// 两盏灯各自剩余点亮时间, 单位 10ms, 归零就灭
static uint16_t status_cnt;
static uint16_t step_cnt;

#if LED_ACTIVE_HIGH
#define LED_ON(p, pin)  DL_GPIO_setPins(p, pin)
#define LED_OFF(p, pin) DL_GPIO_clearPins(p, pin)
#else
#define LED_ON(p, pin)  DL_GPIO_clearPins(p, pin)
#define LED_OFF(p, pin) DL_GPIO_setPins(p, pin)
#endif

void led_status_flash(void)
{
    LED_ON(LED_STATUS_PORT, LED_STATUS_PIN);
    status_cnt = LED_FLASH_MS / 10;
}

void led_step_flash(void)
{
    LED_ON(LED_STEP_PORT, LED_STEP_PIN);
    step_cnt = LED_FLASH_MS / 10;
}

void led_tick_10ms(void)
{
    if(status_cnt) {
        status_cnt--;
        if(!status_cnt) LED_OFF(LED_STATUS_PORT, LED_STATUS_PIN);
    }
    if(step_cnt) {
        step_cnt--;
        if(!step_cnt) LED_OFF(LED_STEP_PORT, LED_STEP_PIN);
    }
}