#ifndef DMMOTOR_H
#define DMMOTOR_H

#include <stdint.h>
#include "bsp_can.h"
#include "motor_def.h"

#define DM_MOTOR_CNT 4

/* MIT 模式量程, 必须与 DMTool 中该电机的 PMAX/VMAX/TMAX 一致 */
#define DM_P_MIN  (-12.5f)
#define DM_P_MAX   12.5f
#define DM_V_MIN  (-10.0f)
#define DM_V_MAX   10.0f
#define DM_T_MIN  (-28.0f)
#define DM_T_MAX   28.0f
#define DM_KP_MIN  0.0f
#define DM_KP_MAX  500.0f
#define DM_KD_MIN  0.0f
#define DM_KD_MAX  5.0f

/* 超过该时间没有收到反馈, 发送任务会把输出全部清零 */
#define DM_FB_TIMEOUT_MS 100.0f

typedef struct
{
    float position;  /* 输出轴角度, rad */
    float velocity;  /* 输出轴角速度, rad/s */
    float torque;    /* 输出轴力矩, N·m */
    float t_mos;     /* MOS 温度, ℃ */
    float t_rotor;   /* 转子温度, ℃ */
    uint8_t state;   /* 错误码 */
    uint8_t id;      /* 电机 ID */
} DM_Motor_Measure_s;

typedef struct
{
    DM_Motor_Measure_s measure;
    CANInstance *motor_can_instance;
    Motor_Working_Type_e stop_flag;

    float position_ref; /* MIT p_des, rad */
    float velocity_ref; /* MIT v_des, rad/s */
    float torque_ref;   /* MIT t_ff, N·m */
    float kp_ref;       /* MIT Kp */
    float kd_ref;       /* MIT Kd */

    uint32_t feedback_cnt;
    uint32_t tx_cnt; /* 成功发出的 MIT 帧数 */
    float last_fb_ms;

    /* 模式命令由 1 kHz 任务统一发送, 避免与 MIT 帧抢同一个 CAN 缓冲区 */
    uint8_t cmd_pending;
    uint8_t pending_cmd;
} DMMotorInstance;

typedef enum
{
    DM_CMD_MOTOR_MODE = 0xfc,    /* 使能, 响应 MIT 指令 */
    DM_CMD_RESET_MODE = 0xfd,    /* 停止/失能 */
    DM_CMD_ZERO_POSITION = 0xfe, /* 把当前位置设为编码器零位(写电机 flash) */
    DM_CMD_CLEAR_ERROR = 0xfb    /* 清除过热错误 */
} DMMotor_Mode_e;

DMMotorInstance *DMMotorInit(CAN_Init_Config_s *can_config);

/* 设置完整 MIT 指令; 发送任务会做量程限幅 */
void DMMotorSetMIT(DMMotorInstance *motor, float position, float velocity,
                   float kp, float kd, float torque);

void DMMotorEnable(DMMotorInstance *motor);
void DMMotorStop(DMMotorInstance *motor);
void DMMotorZero(DMMotorInstance *motor);
void DMMotorClearError(DMMotorInstance *motor);

/* 由 motor_task 的 1 kHz 任务调用, 发送各 DM 电机的模式/MIT 帧 */
void DMMotorControl(void);

#endif // !DMMOTOR_H
