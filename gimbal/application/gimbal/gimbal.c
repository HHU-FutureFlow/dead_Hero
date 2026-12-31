#include "gimbal.h"
#include "robot_def.h"
#include "dm4310.h"
#include "controller.h"
#include "ins_task.h"
#include "message_center.h"
#include "general_def.h"
#include "can_comm.h"
#include "bsp_dwt.h"
#include <math.h>

static attitude_t *gimba_IMU_data;
/* pitch DM4310 在云台板 CAN2（MIT 力矩），用 IMU Pitch/Gyro 做反馈。 */
static DM4310MotorInstance *pitch_motor;

static PIDInstance pitch_angle_pid, pitch_speed_pid;
/* 2026-12-27 (yp.csv 调参):
 *   - 静差大 (|e| 到 3.5°) 的根因 = 重力前馈只有常数 −0.5 (只在 θ≈−6° 准) → 改成角度函数 (见下)
 *   - 积分慢 (Ki 1.5 → 残差几十秒才收敛) → Ki 1.5→4.0
 *   - 小幅加硬: Kp 14→16, 速度环 2.2→2.5 (上次 22/2.0+4.0 抖过, 这次只动一点) */
static PID_Init_Config_s pitch_angle_cfg = {
    .Kp = 16.0f, .Ki = 4.0f, .Kd = 0,
    .Improve = PID_Trapezoid_Intergral | PID_Integral_Limit | PID_Derivative_On_Measurement,
    .IntegralLimit = 1.0f, .MaxOut = 2.5f,
};
static PID_Init_Config_s pitch_speed_cfg = {
    .Kp = 2.5f, .Ki = 0, .Kd = 0,
    .Improve = PID_Trapezoid_Intergral | PID_Integral_Limit | PID_Derivative_On_Measurement,
    .IntegralLimit = 0.0f, .MaxOut = 4.0f,
};

/* ==== pitch 重力前馈 (2026-12-27): 由 yp.csv 稳态数据拟合 ====
 * 稳态时 力矩指令 = 2.2×(14·e_rad + Iout) − 0.5 = 所需重力力矩 τ_g(θ)
 * 取 11 个稳态平台点 (θ −26°..+12°, |e| 0~3.5°) 拟合:
 *   τ_g(θ) ≈ C0 + A·cos(θ) + B·sin(θ)   [N·m, 与 torque 指令同号; θ = IMU Pitch, rad]
 * 旧值: 常数 −0.5 (只在 θ≈−6° 附近准 → 其它角度静差 1~3.5°)
 * 本式在 θ=−5.9° 给 −0.53 (≈旧值), +12° 给 −2.6, −20° 给 +0.4, −26° 给 +0.9 */
#define PITCH_GRAV_C0   (-10.356f)
#define PITCH_GRAV_A    (9.247f)
#define PITCH_GRAV_B    (-6.108f)

/* pitch 速度观测 (VarScope 直读), 单位 °/s */
volatile float pitch_speed_target_dps; /* 角度环输出 = 速度环给定, °/s */
volatile float pitch_speed_dps;        /* IMU Gyro[0] 实际俯仰角速度, °/s */
/* pitch 角度观测 (VarScope 直读), 单位 度 */
volatile float pitch_angle_target_deg; /* pitch 目标角度, 度 (IMU Pitch 域) */
volatile float pitch_angle_deg;        /* IMU Pitch 实际角度, 度 */
volatile float pitch_enc_deg;          /* 编码器角度, 度 (仅参考) */
volatile float pitch_torque_nm;        /* 实际下发力矩(N·m), 含重力前馈 */

/* IMU 姿态观测 (VarScope 直读, 诊断 IMU Pitch 用): 度 / rad/s / 四元数 */
volatile float dbg_imu_pitch = 0.0f;
volatile float dbg_imu_roll = 0.0f;
volatile float dbg_imu_yaw = 0.0f;
volatile float dbg_imu_yaw_total = 0.0f;
volatile float dbg_imu_gyro[3];
volatile float dbg_imu_q[4];

/* yaw 角度观测 (云台板, VarScope 直读, 度, IMU 域, 与底盘 yaw_angle_* 同源):
 *   yaw_angle_target_deg = 本地 yaw 目标 gimbal_cmd_recv.yaw (也经 0x350 发底盘)
 *   yaw_angle_deg        = IMU 累计航向角 YawTotalAngle (底盘 yaw 位置环用的就是它) */
volatile float yaw_angle_target_deg = 0.0f;
volatile float yaw_angle_deg = 0.0f;
/* yaw 电机编码器单圈角(0~360°, 度, 来自底盘板 0x351): 不漂的机械参考;
 * 和 IMU YawTotalAngle 对比可判"枪口偏了"是真转了(编码器也变)还是 IMU 漂了(编码器不变) */
volatile float dbg_yaw_single_round_deg = 0.0f;

typedef enum { EN_DISABLED = 0, EN_CLEARING, EN_ENABLING, EN_ENABLED } DMEnableState_e;
static DMEnableState_e pitch_en_state;
static float pitch_state_ms;

static unsigned int PitchEnableStep(const DM4310Motor_Measure_s *fb, unsigned int want, float now)
{
    if (!pitch_motor)
        return 0;
    switch (pitch_en_state)
    {
    case EN_DISABLED:
        if (!want)
            break;
        if (fb->online && fb->state > 1)
        {
            DM4310MotorClearFault(pitch_motor);
            pitch_en_state = EN_CLEARING;
        }
        else
        {
            DM4310MotorEnable(pitch_motor);
            pitch_en_state = EN_ENABLING;
        }
        pitch_state_ms = now;
        break;
    case EN_CLEARING:
        if (!fb->online || fb->state == 0)
        {
            pitch_en_state = EN_DISABLED;
            pitch_state_ms = now;
        }
        else if (now - pitch_state_ms >= 200.0f)
        {
            DM4310MotorClearFault(pitch_motor);
            pitch_state_ms = now;
        }
        break;
    case EN_ENABLING:
        if (fb->online && fb->state == 1)
            pitch_en_state = EN_ENABLED;
        else if (now - pitch_state_ms >= 200.0f)
        {
            pitch_en_state = (fb->online && fb->state > 1) ? EN_CLEARING : EN_DISABLED;
            pitch_state_ms = now;
        }
        break;
    case EN_ENABLED:
        if (!fb->online || fb->state != 1)
        {
            pitch_en_state = EN_DISABLED;
            pitch_state_ms = now;
        }
        break;
    }
    return pitch_en_state == EN_ENABLED;
}

static CANCommInstance *yaw_can_comm;
static Yaw_Ctrl_Cmd_s yaw_cmd_send;
static Yaw_Upload_Data_s yaw_feedback_recv;
static uint16_t yaw_motor_single_round_angle;

static Publisher_t *gimbal_pub;
static Subscriber_t *gimbal_sub;
static Gimbal_Upload_Data_s gimbal_feedback_data;
static Gimbal_Ctrl_Cmd_s gimbal_cmd_recv;

void GimbalInit(void)
{
    gimba_IMU_data = INS_Init();

    DM4310Motor_Init_Config_s cfg = {
        .can_init_config = 
        {
            .can_handle = &hcan2, 
            .tx_id = 0x004, 
            .rx_id = 0x014, 
            .id_type = CAN_ID_STD
        },
        .position_range = 12.5f, .velocity_range = 30.0f, .torque_range = 10.0f, .torque_limit = 10.0f,
    };
    pitch_motor = DM4310MotorInit(&cfg);

    CANComm_Init_Config_s yaw_comm = {
        .can_config =
        {
            .can_handle = &hcan1, 
            /* [1228] 0x350/0x351 → 0x101/0x102: 板间报文改到 0x1xx, CAN 仲裁优先于 0x200 电机帧 (两板同步改) */
            .tx_id = 0x101, 
            .rx_id = 0x102
        },
        .recv_data_len = sizeof(Yaw_Upload_Data_s),
        .send_data_len = sizeof(Yaw_Ctrl_Cmd_s),
        .daemon_count = 10,
    };
    yaw_can_comm = CANCommInit(&yaw_comm);

    gimbal_pub = PubRegister("gimbal_feed", sizeof(Gimbal_Upload_Data_s));
    gimbal_sub = SubRegister("gimbal_cmd", sizeof(Gimbal_Ctrl_Cmd_s));

    PIDInit(&pitch_angle_pid, &pitch_angle_cfg);
    PIDInit(&pitch_speed_pid, &pitch_speed_cfg);
}

void GimbalTask(void)
{
    SubGetMessage(gimbal_sub, &gimbal_cmd_recv);

    /* IMU 姿态观测(诊断 IMU Pitch): 从 INS 直读 */
    dbg_imu_pitch = gimba_IMU_data->Pitch;
    dbg_imu_roll = gimba_IMU_data->Roll;
    dbg_imu_yaw = gimba_IMU_data->Yaw;
    dbg_imu_yaw_total = gimba_IMU_data->YawTotalAngle;
    dbg_imu_gyro[0] = gimba_IMU_data->Gyro[0];
    dbg_imu_gyro[1] = gimba_IMU_data->Gyro[1];
    dbg_imu_gyro[2] = gimba_IMU_data->Gyro[2];
    dbg_imu_q[0] = INS.q[0];
    dbg_imu_q[1] = INS.q[1];
    dbg_imu_q[2] = INS.q[2];
    dbg_imu_q[3] = INS.q[3];

    /* yaw 角度观测 (云台板本地: 目标 + IMU 航向角) */
    yaw_angle_target_deg = gimbal_cmd_recv.yaw;
    yaw_angle_deg = gimba_IMU_data->YawTotalAngle;

    /* pitch 目标 = 云台板命令(上电初始 105°, 之后右摇杆纵向积分调整) */

    /* pitch 角度/速度观测 (VarScope 直读) */
    pitch_angle_target_deg = gimbal_cmd_recv.pitch;
    pitch_angle_deg = gimba_IMU_data->Pitch; /* 位置反馈 = IMU Pitch(度) */
    pitch_speed_dps = gimba_IMU_data->Gyro[0] * RAD_2_DEGREE;
    pitch_speed_target_dps = 0.0f;

    /* ---- pitch DM4310 ---- */
    DM4310Motor_Measure_s pfb = {0};
    DM4310MotorGetFeedback(pitch_motor, &pfb);
    pitch_enc_deg = pfb.position * RAD_2_DEGREE; /* 编码器角度(度), 仅参考 */
    float now = DWT_GetTimeline_ms();
    unsigned int p_enabled = PitchEnableStep(&pfb, gimbal_cmd_recv.gimbal_mode != GIMBAL_ZERO_FORCE, now);

    /* 使能上升沿复位 PID: 否则首拍 dt = 从 PIDInit 到使能的时长(可达数秒),
     * ITerm = Ki*Err*dt 会让积分一上来就顶到 IntegralLimit -> 之后冲过头/停不到位 */
    static uint8_t pitch_pid_armed = 0;
    if (p_enabled && !pitch_pid_armed)
    {
        PIDInit(&pitch_angle_pid, &pitch_angle_cfg);
        PIDInit(&pitch_speed_pid, &pitch_speed_cfg);
    }
    pitch_pid_armed = (uint8_t)p_enabled;

    if (p_enabled && pfb.online && isfinite(gimba_IMU_data->Pitch) && isfinite(gimba_IMU_data->Gyro[0]))
    {
        /* 位置反馈 = IMU Pitch; 取负统一到原编码器正方向(实测编码器增大 <-> IMU Pitch 减小) */
        float pitch_measure = -gimba_IMU_data->Pitch * DEGREE_2_RAD; /* IMU Pitch(rad), 取负 */
        float pitch_ref = -gimbal_cmd_recv.pitch * DEGREE_2_RAD;     /* 目标(IMU Pitch 度) -> rad, 取负 */
        float speed_ref = PIDCalculate(&pitch_angle_pid, pitch_measure, pitch_ref);
        pitch_speed_target_dps = speed_ref * RAD_2_DEGREE;
        float torque_pid = PIDCalculate(&pitch_speed_pid, -gimba_IMU_data->Gyro[0], speed_ref); /* 陀螺符号与编码器方向相反, 取负做阻尼 */
        /* 重力前馈: 按 pitch 角 (IMU Pitch) 的拟合式, 代替原来的常数 −0.5 */
        float pitch_rad_ff = gimba_IMU_data->Pitch * DEGREE_2_RAD;
        float gravity_ff = PITCH_GRAV_C0 + PITCH_GRAV_A * cosf(pitch_rad_ff) +
                           PITCH_GRAV_B * sinf(pitch_rad_ff);
        float torque = 1.0f * torque_pid + gravity_ff; /* 重力前馈(角度拟合) */
        pitch_torque_nm = torque;
        if (isfinite(torque))
            DM4310MotorSetTorque(pitch_motor, torque);
        else
            DM4310MotorStop(pitch_motor);
    }
    else if (pitch_en_state == EN_DISABLED)
    {
        DM4310MotorStop(pitch_motor);
    }

    /* ---- yaw 目标 / IMU 航向角 / 陀螺速度反馈转发 (0x350) ---- */
    yaw_cmd_send.yaw_target_deg = gimbal_cmd_recv.yaw;
    yaw_cmd_send.yaw_imu_deg = gimba_IMU_data->YawTotalAngle; /* IMU 累计航向角 -> 底盘 yaw 角度环反馈 */
    yaw_cmd_send.yaw_gyro = GYRO2GIMBAL_DIR_YAW * gimba_IMU_data->Gyro[2];
    yaw_cmd_send.enable = (gimbal_cmd_recv.gimbal_mode != GIMBAL_ZERO_FORCE);
    CANCommSend(yaw_can_comm, (uint8_t *)&yaw_cmd_send);

    if (CANCommIsOnline(yaw_can_comm))
    {
        yaw_feedback_recv = *(Yaw_Upload_Data_s *)CANCommGet(yaw_can_comm);
        yaw_motor_single_round_angle = yaw_feedback_recv.yaw_motor_single_round_angle;
    }
    dbg_yaw_single_round_deg = (float)yaw_motor_single_round_angle;

    float psingle = pfb.online ? fmodf(pfb.position * RAD_2_DEGREE, 360.0f) : 0.0f;
    if (psingle < 0)
        psingle += 360.0f;

    gimbal_feedback_data.gimbal_imu_data = *gimba_IMU_data;
    gimbal_feedback_data.yaw_motor_single_round_angle = yaw_motor_single_round_angle;
    gimbal_feedback_data.pitch_motor_single_round_angle = (uint16_t)psingle;
    PubPushMessage(gimbal_pub, (void *)&gimbal_feedback_data);
}
