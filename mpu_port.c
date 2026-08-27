#include "mpu_port.h"
#include "delay.h"

#define MPU6050_ADDR 0x68

#define REG_SMPLRT_DIV   0x19
#define REG_CONFIG       0x1A
#define REG_GYRO_CONFIG  0x1B
#define REG_ACCEL_CONFIG 0x1C
#define REG_PWR_MGMT_1   0x6B
#define REG_WHO_AM_I     0x75
#define REG_ACCEL_XOUT_H 0x3B

/* I2C写: 向 addr 的 reg 寄存器连续写 len 字节 */
int MPU_Write_Len(unsigned char addr, unsigned char reg, unsigned char len, unsigned char *buf) {
    volatile uint32_t timeout = 10000;
    while (!(DL_I2C_getControllerStatus(MPU6050_INST) & DL_I2C_CONTROLLER_STATUS_IDLE)) {
        if (DL_I2C_getControllerStatus(MPU6050_INST) & DL_I2C_CONTROLLER_STATUS_ERROR) return -1;
        if (--timeout == 0) return -1;
    }

    DL_I2C_transmitControllerData(MPU6050_INST, reg);
    DL_I2C_startControllerTransfer(MPU6050_INST, addr, DL_I2C_CONTROLLER_DIRECTION_TX, len + 1);

    for (uint16_t i = 0; i < len; i++) {
        timeout = 10000;
        while (DL_I2C_isControllerTXFIFOFull(MPU6050_INST)) {
            if (DL_I2C_getControllerStatus(MPU6050_INST) & DL_I2C_CONTROLLER_STATUS_ERROR) return -2;
            if (--timeout == 0) return -2;
        }
        DL_I2C_transmitControllerData(MPU6050_INST, buf[i]);
    }

    timeout = 10000;
    while (DL_I2C_getControllerStatus(MPU6050_INST) & DL_I2C_CONTROLLER_STATUS_BUSY) {
        if (DL_I2C_getControllerStatus(MPU6050_INST) & DL_I2C_CONTROLLER_STATUS_ERROR) return -3;
        if (--timeout == 0) return -3;
    }
    timeout = 10000;
    while (!(DL_I2C_getControllerStatus(MPU6050_INST) & DL_I2C_CONTROLLER_STATUS_IDLE)) {
        if (DL_I2C_getControllerStatus(MPU6050_INST) & DL_I2C_CONTROLLER_STATUS_ERROR) return -4;
        if (--timeout == 0) return -4;
    }
    return 0;
}

/* I2C读: 先写寄存器地址, 再读回 len 字节 */
int MPU_Read_Len(unsigned char addr, unsigned char reg, unsigned char len, unsigned char *buf) {
    volatile uint32_t timeout;

    timeout = 10000;
    while (!(DL_I2C_getControllerStatus(MPU6050_INST) & DL_I2C_CONTROLLER_STATUS_IDLE)) {
        if (DL_I2C_getControllerStatus(MPU6050_INST) & DL_I2C_CONTROLLER_STATUS_ERROR) return -1;
        if (--timeout == 0) return -1;
    }

    DL_I2C_transmitControllerData(MPU6050_INST, reg);
    DL_I2C_startControllerTransfer(MPU6050_INST, addr, DL_I2C_CONTROLLER_DIRECTION_TX, 1);

    timeout = 10000;
    while (DL_I2C_getControllerStatus(MPU6050_INST) & DL_I2C_CONTROLLER_STATUS_BUSY) {
        if (DL_I2C_getControllerStatus(MPU6050_INST) & DL_I2C_CONTROLLER_STATUS_ERROR) return -2;
        if (--timeout == 0) return -2;
    }
    timeout = 10000;
    while (!(DL_I2C_getControllerStatus(MPU6050_INST) & DL_I2C_CONTROLLER_STATUS_IDLE)) {
        if (DL_I2C_getControllerStatus(MPU6050_INST) & DL_I2C_CONTROLLER_STATUS_ERROR) return -3;
        if (--timeout == 0) return -3;
    }

    DL_I2C_startControllerTransfer(MPU6050_INST, addr, DL_I2C_CONTROLLER_DIRECTION_RX, len);

    for (uint16_t i = 0; i < len; i++) {
        timeout = 10000;
        while (DL_I2C_isControllerRXFIFOEmpty(MPU6050_INST)) {
            if (DL_I2C_getControllerStatus(MPU6050_INST) & DL_I2C_CONTROLLER_STATUS_ERROR) return -4;
            if (--timeout == 0) return -5;
        }
        buf[i] = DL_I2C_receiveControllerData(MPU6050_INST);
    }

    timeout = 10000;
    while (DL_I2C_getControllerStatus(MPU6050_INST) & DL_I2C_CONTROLLER_STATUS_BUSY) {
        if (DL_I2C_getControllerStatus(MPU6050_INST) & DL_I2C_CONTROLLER_STATUS_ERROR) return -6;
        if (--timeout == 0) return -6;
    }
    timeout = 10000;
    while (!(DL_I2C_getControllerStatus(MPU6050_INST) & DL_I2C_CONTROLLER_STATUS_IDLE)) {
        if (DL_I2C_getControllerStatus(MPU6050_INST) & DL_I2C_CONTROLLER_STATUS_ERROR) return -7;
        if (--timeout == 0) return -7;
    }
    return 0;
}

/* 6050初始化(裸数据模式, 不用DMP) */
int MPU6050_Init_Raw(void)
{
    unsigned char data;

    // 1. 器件复位
    data = 0x80;   // DEVICE_RESET
    if(MPU_Write_Len(MPU6050_ADDR, REG_PWR_MGMT_1, 1, &data)) return -1;
    delay_ms(100);

    // 2. 唤醒 + 时钟源 = PLL
    data = 0x01;
    if(MPU_Write_Len(MPU6050_ADDR, REG_PWR_MGMT_1, 1, &data)) return -2;
    delay_ms(10);

    // 3. 采样分频: 1kHz/(1+9) = 100Hz
    data = 9;
    if(MPU_Write_Len(MPU6050_ADDR, REG_SMPLRT_DIV, 1, &data)) return -3;

    // 4. 低通 42Hz
    data = 0x03;
    if(MPU_Write_Len(MPU6050_ADDR, REG_CONFIG, 1, &data)) return -4;

    // 5. 陀螺 ±2000°/s
    data = 0x18;
    if(MPU_Write_Len(MPU6050_ADDR, REG_GYRO_CONFIG, 1, &data)) return -5;

    // 6. 加速度计 ±2g
    data = 0x00;
    if(MPU_Write_Len(MPU6050_ADDR, REG_ACCEL_CONFIG, 1, &data)) return -6;

    // 7. 器件ID校验
    if(MPU_Read_Len(MPU6050_ADDR, REG_WHO_AM_I, 1, &data)) return -7;
    if(data != 0x68) return -8;

    return 0;
}

/* 读3轴加速度+3轴陀螺(14字节, 大端int16)
 * 寄存器布局(0x3B起): [0..5]=AX,AY,AZ  [6..7]=温度  [8..13]=GX,GY,GZ
 * 注意: 陀螺偏移量必须是 8(不是6, 6是温度!) */
int MPU6050_Read_Raw(int16_t *acc, int16_t *gyro)
{
    unsigned char buf[14];
    if(MPU_Read_Len(MPU6050_ADDR, REG_ACCEL_XOUT_H, 14, buf)) return -1;
    for(int i = 0; i < 3; i++) acc[i]  = (int16_t)((buf[i*2] << 8) | buf[i*2+1]);
    for(int i = 0; i < 3; i++) gyro[i] = (int16_t)((buf[8+i*2] << 8) | buf[8+i*2+1]);
    return 0;
}