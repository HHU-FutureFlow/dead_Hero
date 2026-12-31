#include "gimbal.h"
#include "robot_def.h"
#include "dm4310.h"
#include "controller.h"
#include "can_comm.h"
#include "general_def.h"
#include "bsp_dwt.h"
#include <math.h>

/* yaw DM4310 在底盘板 CAN2（MIT 力矩）。云台板经 CAN1 0x350 发目标角度 + 陀螺速度，底盘回 0x351。 */
static DM4310MotorInstance *yaw_motor;
static CANCommInstance *yaw_can_comm;
volatile uint8_t comm_yaw_online = 0;
/* yaw 角度观测 (VarScope 直读, 度, IMU 域):
 *   yaw_angle_target_deg = 目标角(0x350 yaw_target_deg)
 *   yaw_angle_deg        = IMU 累计航向角 YawTotalAngle(云台板 0x350 发来) */
volatile float yaw_angle_target_deg = 0.0f;
volatile float yaw_angle_deg = 0.0f;
volatile float dbg_yaw_gyro = 0.0f;
/* yaw 速度观测 (VarScope 直读, °/s, IMU 域, 两者同号可直接比):
 *   yaw_speed_target_dps = 角度环输出(= 速度环给定)
 *   yaw_speed_dps        = IMU yaw 陀螺实际角速度(从云台板 0x350 收来的 yaw_gyro 取反, 与速度环反馈一致) */
volatile float yaw_speed_target_dps = 0.0f;
volatile float yaw_speed_dps = 0.0f;
/* 编码器单圈角 (0~360°, 度): "云台系" offset_angle 的标定/观察用
 * (= yaw 电机输出轴 fmod(fb.position) 的角度; 云台正对车头时读到的值 A 就是 YAW_ALIGN_ANGLE) */
volatile float yaw_single_round_deg = 0.0f;
/* yaw 失能诊断 (VarScope 直读):
 *   dbg_yaw_enable   = 云台板发来的 enable
 *   dbg_yaw_en_state = YawEnableStep 状态 (0 disabled / 1 clearing / 2 enabling / 3 enabled)
 *   dbg_yaw_fb_online / dbg_yaw_fb_state = 电机反馈在线 / 状态 (1=使能, >1=驱动器故障)
 *   dbg_yaw_temp     = 电机温度
 *   dbg_yaw_disable_reason = 位图: 0x01 !enabled, 0x02 !fb.online, 0x04 !isfinite(fb.position),
 *                                0x08 !isfinite(yaw_imu_deg), 0x10 !isfinite(yaw_gyro), 0x20 temp>=60
 *   (0 = 没被这些条件拦, 闭环在跑) */
volatile uint8_t dbg_yaw_enable = 0;
volatile uint8_t dbg_yaw_en_state = 0;
volatile uint8_t dbg_yaw_fb_online = 0;
volatile uint8_t dbg_yaw_fb_state = 0;
volatile float dbg_yaw_temp = 0.0f;
volatile uint8_t dbg_yaw_disable_reason = 0;
static Yaw_Ctrl_Cmd_s yaw_cmd_recv;
static Yaw_Upload_Data_s yaw_feedback_send;

static PIDInstance yaw_angle_pid, yaw_speed_pid;
/* yaw 刚度试过 22/2.0 + 4.0、20/1.8 + 3.4 都会抖 -> 回退到加硬前的 14/1.5 + 2.2
 * 2026-12-27 (yp.csv 调参):
 *   - 稳态残差 0.2~1.5° 衰减极慢 (Ki 1.5 → 积分时间常数 ~9s) → Ki 1.5→5.0, IntegralLimit 0.8→1.0
 *   - 小幅加硬: Kp 14→16, 速度环 2.2→2.5 (没到上次会抖的 22/4.0)
 *   - 机动时力矩顶到 torque_limit 1.5 → 提到 2.0 (见 GimbalInit) 让回正快一点 */
static PID_Init_Config_s yaw_angle_cfg = {
    .Kp = 16.0f,
    .Ki = 5.0f,
    .Kd = 0,
    .Improve = PID_Trapezoid_Intergral | PID_Integral_Limit | PID_Derivative_On_Measurement,
    .IntegralLimit = 1.0f,
    .MaxOut = 2.5f,
};
static PID_Init_Config_s yaw_speed_cfg = {
    .Kp = 2.5f,
    .Ki = 0,
    .Kd = 0,
    .Improve = PID_Trapezoid_Intergral | PID_Integral_Limit | PID_Derivative_On_Measurement,
    .IntegralLimit = 0.0f,
    .MaxOut = 4.0f,
};

typedef enum
{
    EN_DISABLED = 0,
    EN_CLEARING,
    EN_ENABLING,
    EN_ENABLED
} YawEnableState_e;
static YawEnableState_e yaw_en_state;
static float yaw_state_ms;
static unsigned int yaw_ref_valid;

static unsigned int YawEnableStep(const DM4310Motor_Measure_s *fb, unsigned int want, float now)
{
    if (!yaw_motor)
        return 0;
    switch (yaw_en_state)
    {
    case EN_DISABLED:
        if (!want)
            break;
        if (fb->online && fb->state > 1)
        {
            DM4310MotorClearFault(yaw_motor);
            yaw_en_state = EN_CLEARING;
        }
        else
        {
            DM4310MotorEnable(yaw_motor);
            yaw_en_state = EN_ENABLING;
        }
        yaw_state_ms = now;
        break;
    case EN_CLEARING:
        if (!fb->online || fb->state == 0)
        {
            yaw_en_state = EN_DISABLED;
            yaw_state_ms = now;
        }
        else if (now - yaw_state_ms >= 200.0f)
        {
            DM4310MotorClearFault(yaw_motor);
            yaw_state_ms = now;
        }
        break;
    case EN_ENABLING:
        if (fb->online && fb->state == 1)
            yaw_en_state = EN_ENABLED;
        else if (now - yaw_state_ms >= 200.0f)
        {
            yaw_en_state = (fb->online && fb->state > 1) ? EN_CLEARING : EN_DISABLED;
            yaw_state_ms = now;
        }
        break;
    case EN_ENABLED:
        if (!fb->online || fb->state != 1)
        {
            yaw_en_state = EN_DISABLED;
            yaw_state_ms = now;
        }
        break;
    }
    return yaw_en_state == EN_ENABLED;
}

void GimbalInit(void)
{
    DM4310Motor_Init_Config_s cfg = {//yaw轴
        .can_init_config = {.can_handle = &hcan2, .tx_id = 0x002, .rx_id = 0x012, .id_type = CAN_ID_STD},
        .position_range = 12.5f, .velocity_range = 30.0f, .torque_range = 10.0f, .torque_limit = 2.0f, /* 2026-12-27: 1.5→2.0 (yp.csv: 机动时顶到 1.5 限幅) */
    };
    yaw_motor = DM4310MotorInit(&cfg);

    CANComm_Init_Config_s comm = {
        /* [1228] 0x350/0x351 → 0x101/0x102: 板间报文改到 0x1xx, CAN 仲裁优先于 0x200 电机帧 (两板同步改) */
        .can_config = {.can_handle = &hcan1, .tx_id = 0x102, .rx_id = 0x101},
        .recv_data_len = sizeof(Yaw_Ctrl_Cmd_s),
        .send_data_len = sizeof(Yaw_Upload_Data_s),
        .daemon_count = 10,
    };
    yaw_can_comm = CANCommInit(&comm);

    PIDInit(&yaw_angle_pid, &yaw_angle_cfg);
    PIDInit(&yaw_speed_pid, &yaw_speed_cfg);
}

void GimbalTask(void)
{
    if (!yaw_motor || !yaw_can_comm)
        return;

    yaw_cmd_recv = *(Yaw_Ctrl_Cmd_s *)CANCommGet(yaw_can_comm);
    comm_yaw_online = CANCommIsOnline(yaw_can_comm);
    yaw_angle_target_deg = yaw_cmd_recv.yaw_target_deg;
    yaw_angle_deg = yaw_cmd_recv.yaw_imu_deg;
    dbg_yaw_gyro = yaw_cmd_recv.yaw_gyro;
    yaw_speed_dps = (-yaw_cmd_recv.yaw_gyro) * RAD_2_DEGREE; /* IMU yaw 实际角速度, °/s */

    DM4310Motor_Measure_s fb = {0};
    DM4310MotorGetFeedback(yaw_motor, &fb);
    /* 编码器单圈角 0~360°: 云台系 offset_angle 用, 失能时也刷新方便标定 */
    float single = fmodf(fb.position * RAD_2_DEGREE, 360.0f);
    if (single < 0)
        single += 360.0f;
    yaw_single_round_deg = single;
    float now = DWT_GetTimeline_ms();

    unsigned int enabled = YawEnableStep(&fb, yaw_cmd_recv.enable, now);

    /* 失能诊断 (VarScope): 记录哪一项把 yaw 拦在闭环外 */
    dbg_yaw_enable = yaw_cmd_recv.enable;
    dbg_yaw_en_state = (uint8_t)yaw_en_state;
    dbg_yaw_fb_online = fb.online;
    dbg_yaw_fb_state = fb.state;
    dbg_yaw_temp = fb.temperature;
    dbg_yaw_disable_reason = 0;
    if (!enabled) dbg_yaw_disable_reason |= 0x01;
    if (!fb.online) dbg_yaw_disable_reason |= 0x02;
    if (!isfinite(fb.position)) dbg_yaw_disable_reason |= 0x04;
    if (!isfinite(yaw_cmd_recv.yaw_imu_deg)) dbg_yaw_disable_reason |= 0x08;
    if (!isfinite(yaw_cmd_recv.yaw_gyro)) dbg_yaw_disable_reason |= 0x10;
    if (fb.temperature >= 60.0f) dbg_yaw_disable_reason |= 0x20;

    if (dbg_yaw_disable_reason)
    {
        if (yaw_en_state == EN_DISABLED)
            DM4310MotorStop(yaw_motor);
        yaw_speed_target_dps = 0.0f;
        yaw_ref_valid = 0;
        yaw_feedback_send.yaw_motor_single_round_angle = 0;
        yaw_feedback_send.online = 0;
        CANCommSend(yaw_can_comm, (uint8_t *)&yaw_feedback_send);
        return;
    }

    if (!yaw_ref_valid)
    {
        PIDInit(&yaw_angle_pid, &yaw_angle_cfg);
        PIDInit(&yaw_speed_pid, &yaw_speed_cfg);
        yaw_ref_valid = 1;
    }

    /* IMU 位置环(外环) + 陀螺仪速度环(内环)：
     * 位置反馈 = 云台板 IMU 累计航向角 YawTotalAngle(度, 0x350 发来), 目标 = yaw_target_deg(度, 同 IMU 域);
     * 速度反馈 = IMU yaw 陀螺(0x350, rad/s), 取负做阻尼。
     * 编码器 fb.position 不再进控制环, 只用于使能状态机/单圈角反馈。 */
    /* 2026-12-27: 目标角(视觉)是 ±180 的绝对角, 而 yaw_imu_deg = YawTotalAngle 是累计角
     * (转过 180° 之后会 >180 或 <−180) → 先按最短路径把误差归一到 (−180,180],
     * 目标取"当前 + 最短误差", 过 ±180 时不会绕 360° 的远路。 */
    float yaw_err_deg = yaw_cmd_recv.yaw_target_deg - yaw_cmd_recv.yaw_imu_deg;
    yaw_err_deg = fmodf(yaw_err_deg + 180.0f, 360.0f) - 180.0f;
    if (yaw_err_deg <= -180.0f)
        yaw_err_deg += 360.0f;
    float yaw_ref = (yaw_cmd_recv.yaw_imu_deg + yaw_err_deg) * DEGREE_2_RAD;
    float yaw_meas = yaw_cmd_recv.yaw_imu_deg * DEGREE_2_RAD;
    float speed_ref = PIDCalculate(&yaw_angle_pid, yaw_meas, yaw_ref);
    yaw_speed_target_dps = speed_ref * RAD_2_DEGREE; /* 角度环输出 = 速度环给定, °/s */
    float torque = PIDCalculate(&yaw_speed_pid, -yaw_cmd_recv.yaw_gyro, speed_ref);
    if (!isfinite(torque))
    {
        DM4310MotorStop(yaw_motor);
    }
    else
    {
        DM4310MotorSetTorque(yaw_motor, torque);
    }

    yaw_feedback_send.yaw_motor_single_round_angle = (uint16_t)single;
    yaw_feedback_send.online = 1;
    CANCommSend(yaw_can_comm, (uint8_t *)&yaw_feedback_send);
}
