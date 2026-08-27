#include "ti_msp_dl_config.h"
#include <stdio.h>
#include "delay.h"
#include "oled.h"
#include "key.h"
#include "motor.h"
#include "mpu6050.h"
#include "led.h"
#include "ntb_time.h"

uint8_t task = 1;        // 当前模式
uint8_t is_start = 0;    // 发车标志
float yaw_start = 1000;  // 发车瞬间航向, motor.c 里当基准用

static int64_t last_key1_time = 0;   // 200ms 防抖
static int64_t last_key2_time = 0;

int main(void)
{
    SYSCFG_DL_init();
    OLED_Init();
    OLED_ColorTurn(0);
    OLED_DisplayTurn(0);
    OLED_Clear();

    NVIC_EnableIRQ(GPIO_MULTIPLE_GPIOB_INT_IRQN);   // 按键+编码器B
    NVIC_EnableIRQ(DC_MOTOR_GPIOA_INT_IRQN);        // 编码器A

    // 顺序别换: 先标定 IMU(2秒别动车), 再开 10ms 定时器
    IMU6050_init();
    motor_init(1);

    motor_set_direction(1, MOTOR_DIR_FWD);
    motor_set_direction(2, MOTOR_DIR_FWD);
    motor_free();    // 上电松刹车, 好手推摆位

    while (1) {
        // KEY1: 切模式, 待机才能切
        if(key1_event)
        {
            key1_event = 0;
            if(get_time_stamp_ms() - last_key1_time > 200)
            {
                last_key1_time = get_time_stamp_ms();
                if(is_start == 0)
                {
                    task = (task % mode_count) + 1;
                    led_status_flash();   // 模式切换成功, 状态灯闪一下
                }
            }
        }

        // KEY2: 发车
        if(key2_event)
        {
            key2_event = 0;
            if(get_time_stamp_ms() - last_key2_time > 200)
            {
                last_key2_time = get_time_stamp_ms();
                if(is_start == 0)
                {
                    car_start();
                    delay_ms(50);
                    is_start = 1;
                }
            }
        }

        // KEY3: 挡位, PB8 闪一下确认
        if(key3_event)
        {
            key3_event = 0;
            if(is_start == 0)
            {
                speed_gear = (speed_gear % SPEED_GEAR_COUNT) + 1;
                led_status_flash();
            }
        }

        char oled_str[50];
        sprintf(oled_str, "m:%d st:%d/%d", task, path_idx, path_len);
        OLED_ShowString(0, 0, (u8 *)oled_str, 16);
        sprintf(oled_str, "start:%d g:%d", is_start, speed_gear);
        OLED_ShowString(0, 16, (u8 *)oled_str, 16);
        sprintf(oled_str, "Yaw: %.2f", current_attitude.yaw);
        OLED_ShowString(0, 32, (u8 *)oled_str, 16);
        sprintf(oled_str, "Dis: %.0f mm", get_distance_mm());
        OLED_ShowString(0, 48, (u8 *)oled_str, 16);
        OLED_Refresh();
    }
}