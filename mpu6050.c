/*
 * mpu6050.c —— 6050 姿态解算
 *
 * roll/pitch: 两状态卡尔曼(角度+零偏), 加速度计算出的角度做观测
 * yaw: 没有磁力计, 只能纯陀螺积分; 零偏用单状态卡尔曼在线修,
 *      只在"确实没在转"的时候修, 免得把真实的慢转弯当零偏吃掉
 *
 * 对外接口和之前一模一样, motor.c 不用改。
 */
#include "mpu6050.h"
#include "mpu_port.h"
#include "led.h"
#include <math.h>

Attitude_t current_attitude;

/* 6050 满量程 ±2000dps / ±2g, 这些换算系数别动 */
#define GYRO_SENS   16.4f
#define ACCEL_SENS  16384.0f
#define DT          0.01f   // 跟 10ms 中断对齐

/* roll/pitch 卡尔曼: Q 大更信陀螺(跟手但抖), R 小更信加速度计(平滑但慢) */
#define KAL_Q_ANGLE 0.005f
#define KAL_Q_BIAS  0.00005f
#define KAL_R       2.2f

/* yaw 零偏更新相关 */
#define YAW_BIAS_Q     0.000015f // 零偏的随机游走
#define YAW_BIAS_R     0.5f      // 观测噪声, 越小零偏收敛越快
#define YAW_BIAS_MAX   1.0f      // |gz| 低于它才允许修零偏(°/s)
#define YAW_STEADY_DEG 0.5f      // gz 平稳判定(°/s)
#define YAW_STEADY_CNT 50        // 连续平稳 0.5s 才修一次
#define YAW_DB_DEG     0.02f     // 积分微死区, 约 2°/s, 滤原地噪声

/* 保护: 连续读失败 100 次(约1s)熔断; 上电标定 200 样本(约2s, 期间别动车) */
#define IMU_FAIL_MAX 100
#define CAL_SAMPLES  200

/* 滤波器状态 */
static float kal_roll_angle, kal_roll_bias;
static float kal_pitch_angle, kal_pitch_bias;
static float P_roll[2][2]  = {{1,0},{0,1}};
static float P_pitch[2][2] = {{1,0},{0,1}};

static float yaw_angle;      // yaw 积分值, 0~360, 相对量
static float yaw_bias;       // 估计出的 z 轴零偏(°/s)
static float yaw_bias_P = 1.0f;
static float gz_lp;          // gz 低通, 平稳判定用
static int   yaw_steady_cnt;

static uint8_t  imu_ready;      // 0 = 已经熔断
static uint16_t imu_fail_cnt;   // 连续读失败计数

static float wrap360(float a)
{
    while(a < 0) a += 360.0f;
    while(a >= 360) a -= 360.0f;
    return a;
}

/* 两状态卡尔曼一步, roll/pitch 共用
 * 模型: 角度 += (角速度-零偏)*dt, 观测是加速度计角度 */
static void kalman_2d(float rate_dps, float meas_deg,
                      float *angle, float *bias, float P[2][2])
{
    float p00, p01, p10, p11;

    /* 预测 */
    *angle += (rate_dps - *bias) * DT;

    p00 = P[0][0]; p01 = P[0][1];
    p10 = P[1][0]; p11 = P[1][1];

    P[0][0] = p00 - DT*(p01 + p10) + DT*DT*p11 + KAL_Q_ANGLE;
    P[0][1] = p01 - DT*p11;
    P[1][0] = p10 - DT*p11;
    P[1][1] = p11 + KAL_Q_BIAS;

    /* 观测更新, H = [1 0] */
    float S  = P[0][0] + KAL_R;
    float K0 = P[0][0] / S;
    float K1 = P[1][0] / S;

    float innov = meas_deg - *angle;
    *angle += K0 * innov;
    *bias  += K1 * innov;

    p00 = P[0][0]; p01 = P[0][1];
    P[0][0] = (1.0f - K0) * p00;
    P[0][1] = (1.0f - K0) * p01;
    P[1][0] = P[1][0] - K1 * p00;
    P[1][1] = P[1][1] - K1 * p01;
}

// 上电初始化: 配寄存器 + 静止 2 秒取零偏。这期间千万别动车
void IMU6050_init(void)
{
    int res = -1;
    for(int i = 0; i < 3; i++)
    {
        res = MPU6050_Init_Raw();
        if(res == 0) break;
        delay_ms(100);
    }
    imu_ready = (res == 0) ? 1 : 0;
    imu_fail_cnt = 0;
    if(res != 0)
    {
        led_status_flash();   // 6050 没认出来, PB8 闪一下(查 I2C 线/AD0 接地/上拉)
        return;
    }

    float gx0 = 0, gy0 = 0, gz0 = 0;
    float ax0 = 0, ay0 = 0, az0 = 0;
    int16_t acc[3], gyro[3];
    for(int i = 0; i < CAL_SAMPLES; i++)
    {
        if(MPU6050_Read_Raw(acc, gyro) == 0)
        {
            gx0 += gyro[0]; gy0 += gyro[1]; gz0 += gyro[2];
            ax0 += acc[0];  ay0 += acc[1];  az0 += acc[2];
        }
        delay_ms(10);
    }
    gx0 /= CAL_SAMPLES; gy0 /= CAL_SAMPLES; gz0 /= CAL_SAMPLES;
    ax0 /= CAL_SAMPLES; ay0 /= CAL_SAMPLES; az0 /= CAL_SAMPLES;

    kal_roll_bias  = gx0 / GYRO_SENS;
    kal_pitch_bias = gy0 / GYRO_SENS;
    yaw_bias       = gz0 / GYRO_SENS;
    yaw_bias_P     = 1.0f;
    gz_lp          = yaw_bias;
    yaw_steady_cnt = 0;

    float axg = ax0 / ACCEL_SENS;
    float ayg = ay0 / ACCEL_SENS;
    float azg = az0 / ACCEL_SENS;
    kal_roll_angle  = atan2f(ayg, azg) * 57.29578f;
    kal_pitch_angle = atan2f(-axg, sqrtf(ayg*ayg + azg*azg)) * 57.29578f;
    yaw_angle = 0;

    P_roll[0][0] = P_roll[1][1] = 1.0f;  P_roll[0][1] = P_roll[1][0] = 0;
    P_pitch[0][0] = P_pitch[1][1] = 1.0f; P_pitch[0][1] = P_pitch[1][0] = 0;
}

// 10ms 周期任务, 由控制中断调用
void IMU6050_task(void)
{
    if(!imu_ready) return;

    int16_t acc[3], gyro[3];
    if(MPU6050_Read_Raw(acc, gyro) != 0)
    {
        imu_fail_cnt ++;
        if(imu_fail_cnt >= IMU_FAIL_MAX)
        {
            imu_ready = 0;
            imu_fail_cnt = 0;
            led_status_flash();   // 熔断了, 车不会再动, PB8 闪一下
        }
        return;
    }
    imu_fail_cnt = 0;

    float ax = acc[0]/ACCEL_SENS, ay = acc[1]/ACCEL_SENS, az = acc[2]/ACCEL_SENS;
    float gx = gyro[0]/GYRO_SENS, gy = gyro[1]/GYRO_SENS, gz = gyro[2]/GYRO_SENS;

    // NaN 防御, 数据异常这周期直接跳过
    if(!(ax==ax && ay==ay && az==az && gx==gx && gy==gy && gz==gz)) return;

    float roll_m  = atan2f(ay, az) * 57.29578f;
    float pitch_m = atan2f(-ax, sqrtf(ay*ay + az*az)) * 57.29578f;

    kalman_2d(gx, roll_m,  &kal_roll_angle,  &kal_roll_bias,  P_roll);
    kalman_2d(gy, pitch_m, &kal_pitch_angle, &kal_pitch_bias, P_pitch);

    /* ---- yaw: 一直积分, 零偏有条件地修 ---- */
    gz_lp += (gz - gz_lp) * 0.2f;

    float rate = gz - yaw_bias;
    float dyaw = rate * DT;
    if(dyaw > YAW_DB_DEG || dyaw < -YAW_DB_DEG)
    {
        yaw_angle = wrap360(yaw_angle + dyaw);
    }

    /* 修零偏的三个条件, 缺一不可:
     * ① |gz| < 1°/s      —— 没在快速转
     * ② gz 平稳           —— 没在加速转
     * ③ 加速度模 ≈ 1g     —— 车是放平不动的 */
    float acc_norm = sqrtf(ax*ax + ay*ay + az*az);
    if((gz > -YAW_BIAS_MAX && gz < YAW_BIAS_MAX) &&
       (gz - gz_lp) > -YAW_STEADY_DEG && (gz - gz_lp) < YAW_STEADY_DEG &&
       acc_norm > 0.9f && acc_norm < 1.1f)
    {
        yaw_steady_cnt ++;
        if(yaw_steady_cnt >= YAW_STEADY_CNT)
        {
            yaw_steady_cnt = YAW_STEADY_CNT;
            float K = yaw_bias_P / (yaw_bias_P + YAW_BIAS_R);
            yaw_bias   += K * (gz - yaw_bias);
            yaw_bias_P *= (1.0f - K);
        }
    }
    else
    {
        yaw_steady_cnt = 0;
    }
    yaw_bias_P += YAW_BIAS_Q;

    current_attitude.yaw   = yaw_angle;
    current_attitude.pitch = kal_pitch_angle;
    current_attitude.roll  = kal_roll_angle;
}