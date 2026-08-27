/*
 * motor.c —— 惯导小车控制核心
 *
 * 10ms 定时器中断里跑状态机, 按路径表顺序执行五种动作,
 * 传感器分工一句话: 编码器管"走多远", 陀螺仪管"朝哪走"。
 *
 *   MOVE_STRAIGHT 直线  : 编码器判终点, yaw 差速闭环保直
 *   MOVE_TURN     原地转 : 纯陀螺仪, 两轮反向转到目标角度
 *   MOVE_ARC      弧线   : 编码器算弧长进度, yaw 修航向(360°+半径=绕一整圈)
 *   MOVE_ARC_S    锐转   : 内轮停外轮动, 累计 yaw 判完成
 *   MOVE_SPIN     转圈   : 原地连续旋转指定角度(如360=转一整圈), radius 忽略
 *
 * 每完成一步步骤灯闪一下, 全走完自动停车松刹车。
 * main.c 只碰按键和 OLED, 不掺和任何控制。
 */
#include "motor.h"
#include "key.h"      // 编码器计数
#include "mpu6050.h"  // current_attitude
#include "led.h"      // 两盏指示灯

extern float yaw_start;   // main.c: 发车瞬间的航向
extern uint8_t task;      // main.c: 当前模式 1~mode_count
extern uint8_t is_start;  // main.c: 0待机 1跑路中

/* ---------- 车体参数, 这俩必须实测 ---------- */
#define CAR_WIDTH_MM     128   // 左右轮中心距, 直接决定弧线半径
#define TURN_SIGN_RIGHT  -1    // 车头右转时 yaw 变大填 1, 变小填 -1(这车是 -1)

/* ---------- 直线 ---------- */
#define STRAIGHT_DUTY    1300   // 基准占空比(0~1300), 整体快慢主要动它
#define RAMP_UP_MM       80     // 起步 80mm 内从最低系数线性拉到满
#define SLOW_ZONE_MM     120    // 到点前 120mm 开始收油门
#define START_MIN_RATIO  0.7f   // 起步最低系数, 太低车会起不来
#define END_MIN_RATIO    0.65f  // 停车前最低系数, 越小进点越稳

/* ---------- 挡位和速度系数 ----------
 * KEY3 切挡, 最终占空比 = 基准 × 模式系数 × 挡位系数, 五类动作全乘。
 */
int speed_gear = 1;   // 默认 1 挡(慢)
static const float gear_speed_factor[3] = {0.85f, 0.98f, 1.2f};   // 1慢/2中/3快
// 每个模式的基础速度系数(与 all_modes 一一对应, 现在是6个模式)
static const float mode_speed_factor[6] = {1.0f, 1.0f, 1.0f, 1.0f, 1.0f, 1.0f};
// 各挡位的 PID 缩放, 速度快了 P/I 要压一点, 不然高速摆头
static const float gear_kp_factor[3] = {3.00f, 3.0f, 3.0f};
static const float gear_ki_factor[3] = {1.6f, 1.1f, 2.0f};

static float current_speed_scale(void)
{
    int m = task - 1;
    if(m < 0) m = 0;
    if(m >= mode_count) m = mode_count - 1;

    int g = speed_gear - 1;
    if(g < 0) g = 0;
    if(g >= SPEED_GEAR_COUNT) g = SPEED_GEAR_COUNT - 1;

    return mode_speed_factor[m] * gear_speed_factor[g];
}

static float pid_kp_scale(void)
{
    int g = speed_gear - 1;
    if(g < 0) g = 0;
    if(g >= SPEED_GEAR_COUNT) g = SPEED_GEAR_COUNT - 1;
    return gear_kp_factor[g];
}

static float pid_ki_scale(void)
{
    int g = speed_gear - 1;
    if(g < 0) g = 0;
    if(g >= SPEED_GEAR_COUNT) g = SPEED_GEAR_COUNT - 1;
    return gear_ki_factor[g];
}

/* ---------- 直线保向(yaw 闭环) ---------- */
static float yaw_k_p = 22;      // 每 1° 航向误差给的差速, 太大车会左右甩
static float yaw_k_i = 0.7;     // 积分速度, 用来压恒定侧偏
static float yaw_total_error;   // 积分累计, 每段直线清零

#define YAW_DEADZONE_DEG 0.5f    // 死区: 误差小于它不纠, 防原地微抖
#define MAX_YAW_I        350.0f  // 积分限幅
#define MAX_PWM_DIFF     350     // 左右差速上限
#define MAX_DIFF_SLEW    50      // 差速每周期最多变这么多, 防猛打方向
#define YAW_FILTER_K     1.0f    // 6050 已卡尔曼滤过, 这里直通就行
#define STRAIGHT_BOOST_CNT 70    // 转弯后进直线的回正加强周期(0.7s)
#define STRAIGHT_BOOST_KP 1.85f  // 回正期间 P 的倍率

/* ---------- 原地转向 / 转圈 ---------- */
#define TURN_DUTY      700     // 转向基准占空比
#define TURN_SLOW_DEG  45.0f   // 剩多少度开始减速
#define TURN_MIN_RATIO 0.50f   // 收尾最低系数
#define TURN_SETTLE_CNT 5      // 转之前先停稳 5 个周期, 防甩尾
#define TURN_DONE_DEG  0.5f    // 误差小于它算到位
#define TURN_DONE_CNT  3       // 连续 3 个周期到位才收工
#define SPIN_TIMEOUT   800     // 转圈超时周期(8秒), 360°留够时间

/* ---------- 弧线 ---------- */
#define MAX_ARC_DIFF         350    // 弧线 yaw 修正差速上限
#define ARC_YAW_KP           15.0f  // 弧线航向增益
#define ARC_RATIO_SCALE      0.70f  // 内轮差速比缩放, 老转过头就调小
#define ARC_ALIGN_DEG        0.5f   // 出口对齐允许误差
#define ARC_ALIGN_TIMEOUT    90     // 出口对齐最多 0.9s
#define ARC_ALIGN_SPEED_RATIO 0.75f // 对齐阶段油门
#define ARC_ALIGN_KP         15.0f  // 对齐小误差增益
#define ARC_SPEED_RATIO      0.85f  // 弧线整体速度系数

/* ---------- 路径表 ----------
 * 改路线就改下面这几张表。
 * value: 直线=mm, 转向/转圈=度(右正左负); radius 只有弧线用, 必须大于半个车宽 64。
 */
typedef struct {
    int8_t  type;
    int32_t value;
    int32_t radius;
} MoveStep_t;

#define MOVE_STRAIGHT 0
#define MOVE_TURN     1
#define MOVE_ARC      2
#define MOVE_ARC_S    3
#define MOVE_SPIN     4   // 原地转圈: value=总角度(如360=转一整圈), radius 忽略(填0)

static const MoveStep_t path_mode1[] = {
    {MOVE_STRAIGHT,   600, 0},
    {MOVE_TURN,        90, 0},
    {MOVE_STRAIGHT,   950, 0},
    {MOVE_TURN,        90, 0},
    {MOVE_STRAIGHT,   650, 0},
};

static const MoveStep_t path_mode2[] = {
    {MOVE_STRAIGHT, 890, 0},
    {MOVE_TURN,      90, 0},
    {MOVE_STRAIGHT, 640, 0},
    {MOVE_TURN,      90, 0},
    {MOVE_STRAIGHT, 240, 0},
    {MOVE_TURN,      90, 0},
    {MOVE_STRAIGHT, 350, 0},
    {MOVE_TURN,      90, 0},
    {MOVE_STRAIGHT, 240, 0},
    {MOVE_TURN,      90, 0},
    {MOVE_STRAIGHT, 630, 0},
    {MOVE_TURN,      90, 0},
    {MOVE_STRAIGHT, 820, 0},
};

static const MoveStep_t path_mode3[] = {
    {MOVE_STRAIGHT, 560, 0},
    {MOVE_ARC_S,     90, 0},
    {MOVE_STRAIGHT, 860, 0},
    {MOVE_ARC_S,     90, 0},
    {MOVE_STRAIGHT, 580, 0},
};

static const MoveStep_t path_mode4[] = {
    {MOVE_STRAIGHT, 580, 0},
    {MOVE_ARC,      90, 340},
    {MOVE_STRAIGHT, 240, 0},
    {MOVE_ARC_S,      90, 0},
    {MOVE_STRAIGHT, 130, 0},
    {MOVE_ARC_S,      90, 0},
    {MOVE_STRAIGHT, 240, 0},
    {MOVE_ARC_S,      90, 0},
    {MOVE_STRAIGHT, 130, 0},
    {MOVE_ARC_S,      90, 0},
    {MOVE_STRAIGHT, 260, 0},
    {MOVE_ARC,      90, 400},
    {MOVE_STRAIGHT, 550, 0},
};

static const MoveStep_t path_mode5[] = {
    {MOVE_STRAIGHT, 580, 0},
    {MOVE_ARC,      90, 370},
    {MOVE_STRAIGHT, 150, 0},
    {MOVE_ARC,     360, 170},
    {MOVE_STRAIGHT, 150, 0},
    {MOVE_ARC,      90, 370},
    {MOVE_STRAIGHT, 550, 0},
};

typedef struct {
    const MoveStep_t *steps;
    int len;
} PathMode_t;

#define PATH_MODE(table) { table, (int)(sizeof(table) / sizeof(table[0])) }

static const PathMode_t all_modes[] = {
    PATH_MODE(path_mode1),
    PATH_MODE(path_mode2),
    PATH_MODE(path_mode3),
    PATH_MODE(path_mode4),
    PATH_MODE(path_mode5),
};
int mode_count = (int)(sizeof(all_modes) / sizeof(all_modes[0]));
/* ---------- 运行状态 ---------- */
static const MoveStep_t *cur_path;    // 当前模式的路径表
int path_len = 0;                     // 总步数(main 显示)
int path_idx = 0;                     // 当前步(main 显示)

static float yaw_target;              // 当前段目标航向
static float yaw_filtered;            // 电机侧的 yaw 滤波值
static int   last_straight_diff;      // 直线差速的历史值, 斜率限幅用
static int   straight_boost_counter;  // 回正加强剩余周期
static int   cur_base;                // 实际输出的基准占空比(平滑过渡)

static float arc_start_yaw;           // 弧线起点航向
static float arc_total_error;         // 弧线航向积分
static float arc_turn_progress;       // 锐转累计转过角度
static float arc_last_yaw;            // 锐转上一周期航向

static float spin_progress;           // 转圈累计转过角度(带符号, 判完成取绝对值)
static float spin_last_yaw;           // 转圈上一周期航向

static int turn_settle_counter;       // 原地转/转圈之前停稳计数
static int turn_done_counter;         // 原地转到位的连续周期数
static int arc_align_counter;         // 一个计数变量, 弧线对齐/转向转圈超时都借它用

static uint32_t counter_start_1;      // 左轮里程基准
static uint32_t counter_start_2;      // 右轮里程基准

/* ---------- 工具 ---------- */

// 航向差, 带 ±180° 回绕, 正=偏右
static float yaw_diff(float cur, float target)
{
    float d = cur - target;
    if(d > 180) d -= 360;
    else if(d < -180) d += 360;
    return d;
}

static float yaw_wrap(float y)
{
    while(y >= 360) y -= 360;
    while(y < 0) y += 360;
    return y;
}

static float yaw_filter(float raw_yaw)
{
    float d = yaw_diff(raw_yaw, yaw_filtered);
    yaw_filtered = yaw_wrap(yaw_filtered + d * YAW_FILTER_K);
    return yaw_filtered;
}

// 双轮平均里程。单相编码器只加不减, 所以每段开始要 reset_distance
float get_distance_mm()
{
    uint32_t c1 = counter_1_A - counter_start_1;
    uint32_t c2 = counter_2_A - counter_start_2;
    float mm1 = (float)c1 * PI * MOTOR_WHEEL_D / MOTOR_BIANMAQI;
    float mm2 = (float)c2 * PI * MOTOR_WHEEL_D / MOTOR_BIANMAQI;
    return (mm1 + mm2) / 2.0f;
}

static void reset_distance()
{
    counter_start_1 = counter_1_A;
    counter_start_2 = counter_2_A;
}

// 直线速度曲线: 起步斜坡 + 到点前收油, 拼成一个梯形
static float speed_ratio(int total_mm)
{
    int dist = (int)get_distance_mm();
    int remain = total_mm - dist;
    float ratio = 1.0f;
    if(dist < RAMP_UP_MM)
    {
        ratio = START_MIN_RATIO + (1.0f - START_MIN_RATIO) * (float)dist / RAMP_UP_MM;
    }
    if(remain < SLOW_ZONE_MM)
    {
        float r = END_MIN_RATIO + (1.0f - END_MIN_RATIO) * (float)remain / SLOW_ZONE_MM;
        if(r < ratio) ratio = r;
    }
    return ratio;
}

// 弧线速度曲线: 只有起步斜坡, 终点靠航向对齐兜底, 不收油
static float speed_ratio_arc(int total_mm)
{
    (void)total_mm;
    int dist = (int)get_distance_mm();
    float ratio = 1.0f;
    if(dist < RAMP_UP_MM)
    {
        ratio = START_MIN_RATIO + (1.0f - START_MIN_RATIO) * (float)dist / RAMP_UP_MM;
    }
    return ratio;
}

// 基准占空比每次只向目标挪一半, 输出不会跳变
static int smooth_base(int desired)
{
    cur_base += (desired - cur_base) * 5 / 10;
    return cur_base;
}

/* ---------- 电机底层 ---------- */

void motor_init(uint8_t motor_id)
{
    DL_GPIO_setPins(DC_MOTOR_STBY_PORT, DC_MOTOR_STBY_PIN);
    if(motor_id == 1){
        DL_GPIO_setPins(DC_MOTOR_AIN1_PORT, DC_MOTOR_AIN1_PIN);
        DL_GPIO_setPins(DC_MOTOR_AIN2_PORT, DC_MOTOR_AIN2_PIN);
        DL_Timer_setCaptureCompareValue(PWMAB_INST, 0, GPIO_PWMAB_C0_IDX);
    }
    else if(motor_id == 2){
        DL_GPIO_setPins(DC_MOTOR_BIN1_PORT, DC_MOTOR_BIN1_PIN);
        DL_GPIO_setPins(DC_MOTOR_BIN2_PORT, DC_MOTOR_BIN2_PIN);
        DL_Timer_setCaptureCompareValue(PWMAB_INST, 0, GPIO_PWMAB_C1_IDX);
    }
    DL_Timer_startCounter(PWMAB_INST);
    DL_Timer_startCounter(MOTOR_PID_INST);
    NVIC_EnableIRQ(MOTOR_PID_INST_INT_IRQN);
}

static int limit_duty(int duty)
{
    if(duty > 1300) duty = 1300;
    if(duty < 0) duty = 0;
    return duty;
}

static void motor_set_duty(uint8_t motor_id, uint32_t duty)
{
    duty = limit_duty(duty);
    if(motor_id == 1){
        DL_Timer_setCaptureCompareValue(PWMAB_INST, duty, GPIO_PWMAB_C0_IDX);
    }
    else if(motor_id == 2){
        DL_Timer_setCaptureCompareValue(PWMAB_INST, duty, GPIO_PWMAB_C1_IDX);
    }
}

// 方向: 0刹车 1/2正反转。MOTOR_INVERT_ID 那一路会先反一下
void motor_set_direction(uint8_t motor_id, uint8_t direction)
{
    if(motor_id == MOTOR_INVERT_ID)
    {
        if(direction == 1) direction = 2;
        else if(direction == 2) direction = 1;
    }

    if(motor_id == 1){
        if(direction == 0){
            DL_GPIO_setPins(DC_MOTOR_AIN1_PORT, DC_MOTOR_AIN1_PIN);
            DL_GPIO_setPins(DC_MOTOR_AIN2_PORT, DC_MOTOR_AIN2_PIN);
        }
        else if(direction == 1){
            DL_GPIO_setPins(DC_MOTOR_AIN1_PORT, DC_MOTOR_AIN1_PIN);
            DL_GPIO_clearPins(DC_MOTOR_AIN2_PORT, DC_MOTOR_AIN2_PIN);
        }
        else if(direction == 2){
            DL_GPIO_clearPins(DC_MOTOR_AIN1_PORT, DC_MOTOR_AIN1_PIN);
            DL_GPIO_setPins(DC_MOTOR_AIN2_PORT, DC_MOTOR_AIN2_PIN);
        }
    }
    else if(motor_id == 2){
        if(direction == 0){
            DL_GPIO_setPins(DC_MOTOR_BIN1_PORT, DC_MOTOR_BIN1_PIN);
            DL_GPIO_setPins(DC_MOTOR_BIN2_PORT, DC_MOTOR_BIN2_PIN);
        }
        else if(direction == 1){
            DL_GPIO_setPins(DC_MOTOR_BIN1_PORT, DC_MOTOR_BIN1_PIN);
            DL_GPIO_clearPins(DC_MOTOR_BIN2_PORT, DC_MOTOR_BIN2_PIN);
        }
        else if(direction == 2){
            DL_GPIO_clearPins(DC_MOTOR_BIN1_PORT, DC_MOTOR_BIN1_PIN);
            DL_GPIO_setPins(DC_MOTOR_BIN2_PORT, DC_MOTOR_BIN2_PIN);
        }
    }
}

void motor_free()
{
    DL_GPIO_clearPins(DC_MOTOR_STBY_PORT, DC_MOTOR_STBY_PIN);
}

static void motor_enable()
{
    DL_GPIO_setPins(DC_MOTOR_STBY_PORT, DC_MOTOR_STBY_PIN);
}

/* ---------- 状态机 ---------- */

// 发车: 记录当前航向当基准, 装载路径, 状态全部清零, 然后放手刹
void car_start()
{
    yaw_start = current_attitude.yaw;
    yaw_target = yaw_start;
    yaw_filtered = yaw_start;
    yaw_total_error = 0;
    arc_total_error = 0;
    last_straight_diff = 0;
    straight_boost_counter = 0;
    turn_settle_counter = 0;
    turn_done_counter = 0;
    arc_align_counter = 0;
    arc_turn_progress = 0;
    arc_last_yaw = current_attitude.yaw;
    spin_progress = 0;
    spin_last_yaw = current_attitude.yaw;
    cur_base = (int)(STRAIGHT_DUTY * current_speed_scale() * START_MIN_RATIO);
    path_idx = 0;

    if(task >= 1 && task <= mode_count)
    {
        cur_path = all_modes[task - 1].steps;
        path_len  = all_modes[task - 1].len;
    }
    else
    {
        cur_path = all_modes[0].steps;
        path_len  = all_modes[0].len;
    }

    // 第一段就是转向/弧线/转圈的话, 目标航向(或转圈状态)要提前算好
    if(cur_path[0].type == MOVE_TURN)
    {
        yaw_target = yaw_wrap(yaw_target + (float)cur_path[0].value * TURN_SIGN_RIGHT);
        turn_settle_counter = TURN_SETTLE_CNT;
        turn_done_counter = 0;
        arc_align_counter = 0;
    }
    else if(cur_path[0].type == MOVE_ARC)
    {
        arc_start_yaw = yaw_target;
        yaw_target = yaw_wrap(arc_start_yaw + (float)cur_path[0].value * TURN_SIGN_RIGHT);
    }
    else if(cur_path[0].type == MOVE_ARC_S)
    {
        yaw_target = yaw_wrap(yaw_target + (float)cur_path[0].value * TURN_SIGN_RIGHT);
    }
    else if(cur_path[0].type == MOVE_SPIN)
    {
        // 转圈不设目标航向, 只清累计角并进入停稳
        turn_settle_counter = TURN_SETTLE_CNT;
        spin_progress = 0;
        spin_last_yaw = current_attitude.yaw;
        arc_align_counter = 0;
    }

    reset_distance();
    motor_enable();
    motor_set_direction(MOTOR_LEFT_ID, MOTOR_DIR_FWD);
    motor_set_direction(MOTOR_RIGHT_ID, MOTOR_DIR_FWD);
    led_status_flash();   // 发车提示, 状态灯闪一下
}

// 完成一步的提示, 就闪个灯
static void point_finish()
{
    led_step_flash();
}

static void car_stop()
{
    motor_set_duty(MOTOR_LEFT_ID, 0);
    motor_set_duty(MOTOR_RIGHT_ID, 0);
    motor_set_direction(MOTOR_LEFT_ID, MOTOR_DIR_FWD);
    motor_set_direction(MOTOR_RIGHT_ID, MOTOR_DIR_FWD);
    is_start = 0;
    motor_free();
}

// 进下一步: 闪灯 + 清本段状态(积分/里程/目标航向)
static void next_step()
{
    point_finish();
    path_idx ++;
    if(path_idx >= path_len)
    {
        car_stop();
        return;
    }
    reset_distance();
    const MoveStep_t *step = &cur_path[path_idx];
    if(step->type == MOVE_TURN)
    {
        yaw_target = yaw_wrap(yaw_target + (float)step->value * TURN_SIGN_RIGHT);
        turn_settle_counter = TURN_SETTLE_CNT;
        turn_done_counter = 0;
        arc_align_counter = 0;
    }
    else if(step->type == MOVE_ARC)
    {
        arc_start_yaw = yaw_target;
        yaw_target = yaw_wrap(arc_start_yaw + (float)step->value * TURN_SIGN_RIGHT);
        arc_total_error = 0;
        arc_align_counter = 0;
    }
    else if(step->type == MOVE_ARC_S)
    {
        yaw_target = yaw_wrap(yaw_target + (float)step->value * TURN_SIGN_RIGHT);
        arc_align_counter = 0;
        arc_turn_progress = 0;
        arc_last_yaw = current_attitude.yaw;
    }
    else if(step->type == MOVE_SPIN)
    {
        // 转圈: 不碰 yaw_target, 只清累计角并进入停稳
        turn_settle_counter = TURN_SETTLE_CNT;
        spin_progress = 0;
        spin_last_yaw = current_attitude.yaw;
        arc_align_counter = 0;
    }
    else
    {
        yaw_total_error = 0;
        last_straight_diff = 0;
        yaw_filtered = current_attitude.yaw;
        straight_boost_counter = STRAIGHT_BOOST_CNT;
    }
}

/* ---------- 五个动作原语 ---------- */

// 直线: 编码器算距离, yaw 误差做 PI 差速。到了就返回 1
static int run_straight(int target_mm)
{
    float dist = get_distance_mm();
    if(dist >= target_mm) return 1;

    float yaw_now = yaw_filter(current_attitude.yaw);
    float yaw_error = yaw_diff(yaw_now, yaw_target);
    float steer = -yaw_error * TURN_SIGN_RIGHT;   // >0 说明要往右修

    // 死区, 不然车会在目标航向上左右抖
    if(steer > -YAW_DEADZONE_DEG && steer < YAW_DEADZONE_DEG)
    {
        steer = 0.0f;
    }
    else
    {
        yaw_total_error += steer * yaw_k_i * pid_ki_scale();
    }
    if(yaw_total_error > MAX_YAW_I) yaw_total_error = MAX_YAW_I;
    if(yaw_total_error < -MAX_YAW_I) yaw_total_error = -MAX_YAW_I;

    // 刚出弯时 P 放大, 把车头尽快拉直
    float kp_now = yaw_k_p * pid_kp_scale();
    if(straight_boost_counter > 0)
    {
        straight_boost_counter --;
        kp_now = yaw_k_p * pid_kp_scale() * STRAIGHT_BOOST_KP;
    }

    int want_diff = (int)(steer * kp_now + yaw_total_error);

    // 差速斜率限幅, 再整体限幅
    int d = want_diff - last_straight_diff;
    if(d > MAX_DIFF_SLEW) d = MAX_DIFF_SLEW;
    if(d < -MAX_DIFF_SLEW) d = -MAX_DIFF_SLEW;
    last_straight_diff += d;
    int diff = last_straight_diff;
    if(diff > MAX_PWM_DIFF) diff = MAX_PWM_DIFF;
    if(diff < -MAX_PWM_DIFF) diff = -MAX_PWM_DIFF;

    int base = smooth_base((int)(STRAIGHT_DUTY * current_speed_scale() * speed_ratio(target_mm)));
    motor_set_duty(MOTOR_LEFT_ID, limit_duty(base + diff));
    motor_set_duty(MOTOR_RIGHT_ID, limit_duty(base - diff));
    return 0;
}

// 原地转: 先停稳, 两轮反向, yaw 到位就收。返回 1 = 转完
static int run_turn()
{
    if(turn_settle_counter > 0)
    {
        turn_settle_counter --;
        motor_set_duty(MOTOR_LEFT_ID, 0);
        motor_set_duty(MOTOR_RIGHT_ID, 0);
        return 0;
    }

    float yaw_now = yaw_filter(current_attitude.yaw);
    float err = yaw_diff(yaw_now, yaw_target);
    float aerr = err < 0 ? -err : err;

    // 连续几个周期都在误差内才算到位
    if(aerr < TURN_DONE_DEG)
    {
        turn_done_counter ++;
        if(turn_done_counter >= TURN_DONE_CNT)
        {
            motor_set_duty(MOTOR_LEFT_ID, 0);
            motor_set_duty(MOTOR_RIGHT_ID, 0);
            motor_set_direction(MOTOR_LEFT_ID, MOTOR_DIR_FWD);
            motor_set_direction(MOTOR_RIGHT_ID, MOTOR_DIR_FWD);
            return 1;
        }
    }
    else
    {
        turn_done_counter = 0;
    }

    // 4 秒转不完也放行, 防止 yaw 抽风时原地打转
    arc_align_counter ++;
    if(arc_align_counter > 400)
    {
        motor_set_duty(MOTOR_LEFT_ID, 0);
        motor_set_duty(MOTOR_RIGHT_ID, 0);
        motor_set_direction(MOTOR_LEFT_ID, MOTOR_DIR_FWD);
        motor_set_direction(MOTOR_RIGHT_ID, MOTOR_DIR_FWD);
        return 1;
    }

    float steer = -err * TURN_SIGN_RIGHT;  // >0 需要右转

    // 快到了就减速, 防止冲过头
    float ratio = aerr / TURN_SLOW_DEG;
    if(ratio > 1.0f) ratio = 1.0f;
    int base = (int)(TURN_DUTY * current_speed_scale() * (TURN_MIN_RATIO + (1.0f - TURN_MIN_RATIO) * ratio));
    if(base < 200) base = 200;

    motor_set_direction(MOTOR_LEFT_ID,  steer > 0 ? MOTOR_DIR_FWD : MOTOR_DIR_REV);
    motor_set_direction(MOTOR_RIGHT_ID, steer > 0 ? MOTOR_DIR_REV : MOTOR_DIR_FWD);
    motor_set_duty(MOTOR_LEFT_ID, limit_duty(base));
    motor_set_duty(MOTOR_RIGHT_ID, limit_duty(base));
    return 0;
}

// 原地转圈: 连续原地旋转指定角度(如360=转一整圈), 方向由 value 符号决定
// 和 MOVE_TURN 的区别: MOVE_TURN 是"转到目标航向", 转一圈会回到原航向判不出来;
// MOVE_SPIN 只累计"转过了多少度", 转满就停, 与航向回绕无关。
// radius 字段无效, 填 0。
static int run_spin()
{
    const MoveStep_t *step = &cur_path[path_idx];
    float angle = (float)step->value;      // 总转角(度), 正=右转圈, 负=左转圈
    if(angle == 0) return 1;

    float target_abs = angle < 0 ? -angle : angle;

    // 开转前先停稳, 和原地转向一样防甩尾
    if(turn_settle_counter > 0)
    {
        turn_settle_counter --;
        motor_set_duty(MOTOR_LEFT_ID, 0);
        motor_set_duty(MOTOR_RIGHT_ID, 0);
        spin_last_yaw = current_attitude.yaw;
        return 0;
    }

    // 增量式累计转角: 带符号累加(噪声正负抵消), 判完成取绝对值,
    // 所以不管 IMU 航向变大还是变小都能正确停
    float yaw_now = current_attitude.yaw;
    float delta = yaw_diff(yaw_now, spin_last_yaw);
    spin_last_yaw = yaw_now;
    spin_progress += delta;

    float aprogress = spin_progress < 0 ? -spin_progress : spin_progress;

    // 转满或超时(8秒)就停
    arc_align_counter ++;
    if(aprogress >= target_abs || arc_align_counter > SPIN_TIMEOUT)
    {
        motor_set_duty(MOTOR_LEFT_ID, 0);
        motor_set_duty(MOTOR_RIGHT_ID, 0);
        motor_set_direction(MOTOR_LEFT_ID, MOTOR_DIR_FWD);
        motor_set_direction(MOTOR_RIGHT_ID, MOTOR_DIR_FWD);
        return 1;
    }

    // 快转完时减速, 防止冲过头
    float remaining = target_abs - aprogress;
    float ratio = remaining / TURN_SLOW_DEG;
    if(ratio > 1.0f) ratio = 1.0f;
    if(ratio < 0.0f) ratio = 0.0f;
    int base = (int)(TURN_DUTY * current_speed_scale() * (TURN_MIN_RATIO + (1.0f - TURN_MIN_RATIO) * ratio));
    if(base < 200) base = 200;

    // 方向固定按命令: 右转圈=左前右后, 左转圈=左后右前
    if(angle > 0)
    {
        motor_set_direction(MOTOR_LEFT_ID,  MOTOR_DIR_FWD);
        motor_set_direction(MOTOR_RIGHT_ID, MOTOR_DIR_REV);
    }
    else
    {
        motor_set_direction(MOTOR_LEFT_ID,  MOTOR_DIR_REV);
        motor_set_direction(MOTOR_RIGHT_ID, MOTOR_DIR_FWD);
    }
    motor_set_duty(MOTOR_LEFT_ID, limit_duty(base));
    motor_set_duty(MOTOR_RIGHT_ID, limit_duty(base));
    return 0;
}

// 大半径弧线: 目标航向随弧长进度线性插值, 差速跟圆
// 里程到弧长后进入出口对齐阶段(纯 yaw 修)
static int run_arc()
{
    const MoveStep_t *step = &cur_path[path_idx];
    float angle = (float)step->value;
    int radius = (int)step->radius;
    if(radius <= CAR_WIDTH_MM / 2 || angle == 0) return 1;

    float arc_len = radius * (angle < 0 ? -angle : angle) * PI / 180.0f;
    float dist = get_distance_mm();
    float dir = angle > 0 ? TURN_SIGN_RIGHT : -TURN_SIGN_RIGHT;

    float progress = dist / arc_len;
    if(progress > 1.0f) progress = 1.0f;
    float target_yaw = yaw_wrap(arc_start_yaw + progress * angle * TURN_SIGN_RIGHT);

    float yaw_error = yaw_diff(current_attitude.yaw, target_yaw);
    float steer = -yaw_error * dir;
    float aerr = yaw_error < 0 ? -yaw_error : yaw_error;

    // 里程到了: 原地小修车头, 修到位或超时就进下一段
    if(dist >= arc_len)
    {
        arc_align_counter ++;
        if(aerr < ARC_ALIGN_DEG || arc_align_counter > ARC_ALIGN_TIMEOUT)
        {
            return 1;
        }
        int base = smooth_base((int)(STRAIGHT_DUTY * current_speed_scale() * ARC_ALIGN_SPEED_RATIO));
        int diff;
        if(aerr > 5.0f)
        {
            diff = steer > 0 ? base : -base;
        }
        else
        {
            diff = (int)(steer * ARC_ALIGN_KP);
        }
        if(diff > base) diff = base;
        if(diff < -base) diff = -base;
        if(angle > 0)
        {
            motor_set_duty(MOTOR_LEFT_ID, limit_duty(base + diff));
            motor_set_duty(MOTOR_RIGHT_ID, limit_duty(base - diff));
        }
        else
        {
            motor_set_duty(MOTOR_LEFT_ID, limit_duty(base - diff));
            motor_set_duty(MOTOR_RIGHT_ID, limit_duty(base + diff));
        }
        return 0;
    }

    arc_align_counter = 0;

    // 内外轮按几何半径比分配油门
    float sr = speed_ratio_arc((int)arc_len);
    float ratio = (float)(radius - CAR_WIDTH_MM / 2) / (float)(radius + CAR_WIDTH_MM / 2);
    int outer_duty = smooth_base((int)(STRAIGHT_DUTY * current_speed_scale() * sr * ARC_SPEED_RATIO));
    int inner_duty = (int)(outer_duty * ratio * ARC_RATIO_SCALE);

    arc_total_error += yaw_k_i * pid_ki_scale() * steer;
    int diff = (int)(steer * ARC_YAW_KP * pid_kp_scale() + arc_total_error);
    if(diff > MAX_ARC_DIFF) diff = MAX_ARC_DIFF;
    else if(diff < -MAX_ARC_DIFF) diff = -MAX_ARC_DIFF;

    if(angle > 0)
    {
        motor_set_duty(MOTOR_LEFT_ID, limit_duty(outer_duty + diff));
        motor_set_duty(MOTOR_RIGHT_ID, limit_duty(inner_duty - diff));
    }
    else
    {
        motor_set_duty(MOTOR_LEFT_ID, limit_duty(inner_duty - diff));
        motor_set_duty(MOTOR_RIGHT_ID, limit_duty(outer_duty + diff));
    }
    return 0;
}

// 锐转: 内轮刹死, 外轮慢慢蹭, 累计转过角度够了就停
static int run_arc_s()
{
    const MoveStep_t *step = &cur_path[path_idx];
    float angle = (float)step->value;
    if(angle == 0) return 1;

    float target_abs = angle < 0 ? -angle : angle;

    float yaw_now = current_attitude.yaw;
    float delta = yaw_diff(yaw_now, arc_last_yaw);
    arc_last_yaw = yaw_now;
    arc_turn_progress += delta;

    float aprogress = arc_turn_progress < 0 ? -arc_turn_progress : arc_turn_progress;

    // 2 秒兜底
    arc_align_counter ++;
    if(aprogress >= target_abs || arc_align_counter > 200)
    {
        return 1;
    }

    float remaining = target_abs - aprogress;
    float ratio = remaining / TURN_SLOW_DEG;
    if(ratio > 1.0f) ratio = 1.0f;
    if(ratio < 0.0f) ratio = 0.0f;
    int base = smooth_base((int)(STRAIGHT_DUTY * current_speed_scale() * ARC_SPEED_RATIO
                        * (TURN_MIN_RATIO + (1.0f - TURN_MIN_RATIO) * ratio)));
    if(base < 150) base = 150;

    if(angle > 0)
    {
        motor_set_duty(MOTOR_LEFT_ID, limit_duty(base));
        motor_set_duty(MOTOR_RIGHT_ID, 0);
    }
    else
    {
        motor_set_duty(MOTOR_LEFT_ID, 0);
        motor_set_duty(MOTOR_RIGHT_ID, limit_duty(base));
    }
    return 0;
}

/* ---------- 10ms 控制中断 ---------- */

// 名字和启动文件对上了的, 别改
void MOTOR_PID_INST_IRQHandler()
{
    switch (DL_Timer_getPendingInterrupt(MOTOR_PID_INST))
    {
    case DL_TIMER_IIDX_LOAD:
        IMU6050_task();   // 先喂陀螺仪
        key3_scan();      // 再扫 KEY3

        if(is_start == 1)
        {
            if(path_idx < path_len)
            {
                const MoveStep_t *step = &cur_path[path_idx];
                if(step->type == MOVE_STRAIGHT)
                {
                    if(run_straight((int)step->value)) next_step();
                }
                else if(step->type == MOVE_TURN)
                {
                    if(run_turn()) next_step();
                }
                else if(step->type == MOVE_ARC)
                {
                    if(run_arc()) next_step();
                }
                else if(step->type == MOVE_ARC_S)
                {
                    if(run_arc_s()) next_step();
                }
                else   // MOVE_SPIN
                {
                    if(run_spin()) next_step();
                }
            }
            else
            {
                car_stop();
            }
        }

        led_tick_10ms();  // 两盏灯的熄灭计时
        break;

    default:
        break;
    }
}