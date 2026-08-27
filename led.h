#ifndef LED_H
#define LED_H

#include "ti_msp_dl_config.h"

// 灯脚直接用 SysConfig 生成的宏(引脚组 LED 的两个成员):
//   当前配置: 状态灯 = PB13, 步骤灯 = PB14
// 以后想换引脚, 去 SysConfig 里改这两个 GPIO 就行, 这里不用动。
// 如果你的 LED 是共阳接法(低电平点亮), 把 LED_ACTIVE_HIGH 改成 0
#define LED_ACTIVE_HIGH 1
#define LED_FLASH_MS    150    // 闪烁时间

// SysConfig 引脚组命名 → led.c 里用的名字
#define LED_STATUS_PORT   LED_PORT
#define LED_STATUS_PIN    LED_LED_STATUS_PIN
#define LED_STEP_PORT     LED_PORT
#define LED_STEP_PIN      LED_LED_STEP_PIN

void led_status_flash(void);   // PB13 状态灯闪一下
void led_step_flash(void);     // PB14 步骤灯闪一下
void led_tick_10ms(void);      // 10ms 中断里调用, 负责到时熄灭

#endif