#ifndef IMU6050_H
#define IMU6050_H

#include "ti_msp_dl_config.h"
#include "delay.h"
#include <stdint.h>

// 姿态结构(与imu601版一致, motor.c/main.c 无需改)
typedef struct {
    float yaw;    // 航向 0~360°(6050为相对值, 以发车时 yaw_start 为基准)
    float pitch;  // 俯仰(度, 卡尔曼滤波)
    float roll;   // 横滚(度, 卡尔曼滤波)
} Attitude_t;

extern Attitude_t current_attitude;  // 卡尔曼滤波后的姿态(motor.c/main.c 使用)

void IMU6050_init(void);  // 上电初始化一次(含2秒静止零偏标定, 期间必须保持静止!)
void IMU6050_task(void);  // 10ms周期: 读原始数据+卡尔曼滤波(在10ms控制中断里调用)

#endif