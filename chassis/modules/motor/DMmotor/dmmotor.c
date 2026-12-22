#include "dmmotor.h"
#include "bsp_dwt.h"
#include "bsp_log.h"
#include "stdlib.h"
#include "string.h"

static DMMotorInstance *dm_motor_instance[DM_MOTOR_CNT];
static uint8_t dm_motor_cnt;

static uint16_t float_to_uint(float x, float x_min, float x_max, uint8_t bits)
{
    if (x < x_min)
        x = x_min;
    if (x > x_max)
        x = x_max;
    return (uint16_t)((x - x_min) * ((float)((1u << bits) - 1u)) / (x_max - x_min));
}

static float uint_to_float(int x_int, float x_min, float x_max, int bits)
{
    return ((float)x_int) * (x_max - x_min) / ((float)((1u << bits) - 1u)) + x_min;
}

static void DMMotorSendMode(DMMotorInstance *motor, DMMotor_Mode_e cmd)
{
    memset(motor->motor_can_instance->tx_buff, 0xff, 7);
    motor->motor_can_instance->tx_buff[7] = (uint8_t)cmd;
    CANTransmit(motor->motor_can_instance, 1.0f);
}

static void DMMotorRequestMode(DMMotorInstance *motor, DMMotor_Mode_e cmd)
{
    motor->pending_cmd = (uint8_t)cmd;
    motor->cmd_pending = 1;
}

static void DMMotorDecode(CANInstance *can)
{
    DMMotorInstance *motor = (DMMotorInstance *)can->id;
    uint8_t *rx = can->rx_buff;
    uint16_t tmp;

    motor->measure.state = (uint8_t)((rx[0] >> 4) & 0x0f);
    motor->measure.id = (uint8_t)(rx[0] & 0x0f);

    tmp = (uint16_t)((rx[1] << 8) | rx[2]);
    motor->measure.position = uint_to_float(tmp, DM_P_MIN, DM_P_MAX, 16);

    tmp = (uint16_t)((rx[3] << 4) | (rx[4] >> 4));
    motor->measure.velocity = uint_to_float(tmp, DM_V_MIN, DM_V_MAX, 12);

    tmp = (uint16_t)(((rx[4] & 0x0f) << 8) | rx[5]);
    motor->measure.torque = uint_to_float(tmp, DM_T_MIN, DM_T_MAX, 12);

    motor->measure.t_mos = (float)rx[6];
    motor->measure.t_rotor = (float)rx[7];

    motor->feedback_cnt++;
    motor->last_fb_ms = DWT_GetTimeline_ms();
}

static void DMMotorSendFrame(DMMotorInstance *motor, float now_ms)
{
    float pos = motor->position_ref;
    float vel = motor->velocity_ref;
    float kp = motor->kp_ref;
    float kd = motor->kd_ref;
    float torque = motor->torque_ref;

    /* 未使能 / 还没收到过反馈 / 反馈超时: 清零所有输出, 防止上电猛冲 */
    if (motor->stop_flag == MOTOR_STOP || motor->feedback_cnt == 0U ||
        (now_ms - motor->last_fb_ms) > DM_FB_TIMEOUT_MS)
    {
        pos = 0.0f;
        vel = 0.0f;
        kp = 0.0f;
        kd = 0.0f;
        torque = 0.0f;
    }

    uint16_t p_int = float_to_uint(pos, DM_P_MIN, DM_P_MAX, 16);
    uint16_t v_int = float_to_uint(vel, DM_V_MIN, DM_V_MAX, 12);
    uint16_t kp_int = float_to_uint(kp, DM_KP_MIN, DM_KP_MAX, 12);
    uint16_t kd_int = float_to_uint(kd, DM_KD_MIN, DM_KD_MAX, 12);
    uint16_t t_int = float_to_uint(torque, DM_T_MIN, DM_T_MAX, 12);

    uint8_t *tx = motor->motor_can_instance->tx_buff;
    tx[0] = (uint8_t)(p_int >> 8);
    tx[1] = (uint8_t)p_int;
    tx[2] = (uint8_t)(v_int >> 4);
    tx[3] = (uint8_t)(((v_int & 0x0f) << 4) | (kp_int >> 8));
    tx[4] = (uint8_t)kp_int;
    tx[5] = (uint8_t)(kd_int >> 4);
    tx[6] = (uint8_t)(((kd_int & 0x0f) << 4) | (t_int >> 8));
    tx[7] = (uint8_t)t_int;

    if (CANTransmit(motor->motor_can_instance, 1.0f))
        motor->tx_cnt++;
}

void DMMotorControl(void)
{
    float now_ms = DWT_GetTimeline_ms();
    for (uint8_t i = 0; i < dm_motor_cnt; i++)
    {
        DMMotorInstance *motor = dm_motor_instance[i];
        if (motor->cmd_pending)
        {
            motor->cmd_pending = 0;
            DMMotorSendMode(motor, (DMMotor_Mode_e)motor->pending_cmd);
        }
        DMMotorSendFrame(motor, now_ms);
    }
}

DMMotorInstance *DMMotorInit(CAN_Init_Config_s *can_config)
{
    if (can_config == NULL || dm_motor_cnt >= DM_MOTOR_CNT)
    {
        LOGERROR("[dm] init failed");
        return NULL;
    }

    DMMotorInstance *motor = (DMMotorInstance *)malloc(sizeof(DMMotorInstance));
    if (motor == NULL)
    {
        LOGERROR("[dm] no memory");
        return NULL;
    }
    memset(motor, 0, sizeof(DMMotorInstance));
    motor->stop_flag = MOTOR_STOP;

    can_config->can_module_callback = DMMotorDecode;
    can_config->id = motor;
    motor->motor_can_instance = CANRegister(can_config);
    if (motor->motor_can_instance == NULL)
    {
        free(motor);
        return NULL;
    }

    dm_motor_instance[dm_motor_cnt++] = motor;
    return motor;
}

void DMMotorSetMIT(DMMotorInstance *motor, float position, float velocity,
                   float kp, float kd, float torque)
{
    if (motor == NULL)
        return;
    motor->position_ref = position;
    motor->velocity_ref = velocity;
    motor->kp_ref = kp;
    motor->kd_ref = kd;
    motor->torque_ref = torque;
}

void DMMotorEnable(DMMotorInstance *motor)
{
    if (motor == NULL)
        return;
    motor->stop_flag = MOTOR_ENALBED;
    DMMotorRequestMode(motor, DM_CMD_MOTOR_MODE);
}

void DMMotorStop(DMMotorInstance *motor)
{
    if (motor == NULL || motor->stop_flag == MOTOR_STOP)
        return;
    motor->stop_flag = MOTOR_STOP;
    DMMotorRequestMode(motor, DM_CMD_RESET_MODE);
}

void DMMotorZero(DMMotorInstance *motor)
{
    if (motor == NULL)
        return;
    DMMotorRequestMode(motor, DM_CMD_ZERO_POSITION);
}

void DMMotorClearError(DMMotorInstance *motor)
{
    if (motor == NULL)
        return;
    DMMotorRequestMode(motor, DM_CMD_CLEAR_ERROR);
}


