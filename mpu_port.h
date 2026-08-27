#ifndef _MPU_PORT_H_
#define _MPU_PORT_H_

#include "ti_msp_dl_config.h"
#include <stdint.h>

//  MPU6050_SCL <--> PA1
//  MPU6050_SDA <--> PA0
//  AD0     <--> GND  (I2C地址 0x68)

// I2C 底层读写(带超时与错误检查, 失败快速返回, 不会卡死中断)
int MPU_Write_Len(unsigned char addr, unsigned char reg, unsigned char len, unsigned char *buf);
int MPU_Read_Len(unsigned char addr, unsigned char reg, unsigned char len, unsigned char *buf);

// 6050 裸数据驱动(不使用DMP)
int MPU6050_Init_Raw(void);                          // 配置 ±2000dps/±2g/42Hz低通/100Hz
int MPU6050_Read_Raw(int16_t *acc, int16_t *gyro);   // 读3轴加速度+3轴陀螺原始值

#endif