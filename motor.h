#ifndef MOTOR_H
#define MOTOR_H

#include "ti_msp_dl_config.h"

#define PI 3.14f

// 里程标定: 推车看 OLED 的 Dis 对不对, 差多少就标多少
#define MOTOR_BIANMAQI 260    // 编码器每转脉冲数
#define MOTOR_WHEEL_D  48     // 轮径 mm

// 电机通道
#define MOTOR_LEFT_ID   1
#define MOTOR_RIGHT_ID  2
#define MOTOR_DIR_FWD   2
#define MOTOR_DIR_REV   1
#define MOTOR_INVERT_ID 2     // 电机2接线反了, 在这里软件反过来

#define SPEED_GEAR_COUNT 3    // 挡位数(1慢 2中 3快)

extern int speed_gear;        // 当前挡位, main.c 的 KEY3 改
extern int mode_count;        // 模式总数
extern int path_idx;          // 跑到第几步(OLED 显示用)
extern int path_len;          // 当前模式总步数(OLED 显示用)

void  motor_init(uint8_t motor_id);                       // 上电初始化+启动10ms控制定时器
void  motor_set_direction(uint8_t motor_id, uint8_t dir); // 方向: 0刹车 1/2正反转
void  motor_free(void);       // 松刹车, 方便手推
void  car_start(void);        // 发车
float get_distance_mm(void);  // 双轮平均里程

// ---------- 原地转圈(独立接口, 不经过路径表, 想在哪触发就在哪调) ----------
// 用法: 先调 spin_start(360.0f) 启动(正=右转圈, 负=左转圈),
//       控制中断每10ms自动调 spin_run(), 转满自动停车松刹车。
void spin_start(float angle_deg);   // 启动一次转圈
int  spin_run(void);                // 周期执行, 返回 1 = 转完

#endif