#include "shoot.h"
#include "robot_def.h"
#include "remote_control.h"
#include "dmmotor.h"
#include "can_comm.h"
#include "general_def.h"
#include "bsp_dwt.h"
#include "SEGGER_RTT.h"

#include <math.h>

/* ============================ DM4340 拨盘配置 ============================ */
/* 换电机/改线时只改这一段 */
#define DIAL_RATIO              1.0f    /* 拨盘转角 / 电机输出轴转角; DM4340 自带减速箱且无外接齿轮, 直连=1.0 */
#define DIAL_DIR                1.0f    /* 击发方向: 1 或 -1 */
#define DIAL_KP                 15.0f   /* MIT 位置刚度, N·m/rad */
#define DIAL_KD                 0.98f   /* MIT 阻尼, N·m/(rad/s) */
/* [改] 让过弹(dial 约 53~60° 处)落在匀速段: 原 480/4000 时 60° 轨迹 T=245ms, 过弹落在减速段
 * (拨盘速度 188->12°/s 不等 -> 入射速度不稳)。改 200/20000: T≈0.31s, 匀速 1°~59° 恒 200°/s。 */
#define DIAL_TRAJ_VMAX_DPS      200.0f  /* 拨盘侧最大速度, °/s */
#define DIAL_TRAJ_ACC_DPS2      20000.0f /* 拨盘侧加速度, °/s^2 */
#define DIAL_REVERSE_DPS        180.0f  /* 反转速度, 拨盘侧 °/s */
//#define SHOOT_REMOTE_TRIGGER    (-500)  /* CH5 拨轮 < -500 触发单发 */
//#define SHOOT_SINGLE_HOLD_MS    700.0f  /* 单发指令保持时间 */
#define DIAL_FB_TIMEOUT_MS      200.0f
#define DIAL_REZERO_MARGIN_RAD  2.0f    /* 距位置量程边界的余量 */
#define DIAL_REZERO_STOP_MS     120.0f
#define DIAL_REZERO_ZERO_MS     200.0f
#define DIAL_REZERO_ENABLE_MS   150.0f
#define DIAL_REZERO_VERIFY_RAD  1.0f
#define DIAL_FAULT_RETRY_MS     500.0f  /* 拨盘故障后自动重试的间隔 */

#define ONE_BULLET_DIAL_DEG (360.0f / (float)NUM_PER_CIRCLE)
#define ONE_BULLET_RAW_RAD  (ONE_BULLET_DIAL_DEG * DEGREE_2_RAD / DIAL_RATIO * DIAL_DIR)

/* 拨盘侧角度/速度 <-> 电机输出轴 rad/rad/s */
static float DialDegToRawRad(float deg)
{
    return deg * DEGREE_2_RAD / DIAL_RATIO * DIAL_DIR;
}

static float RawRadToDialDeg(float rad)
{
    return rad * DIAL_RATIO * DIAL_DIR * RAD_2_DEGREE;
}

typedef enum
{
    DIAL_ZERO_IDLE = 0,
    DIAL_ZERO_STOP,
    DIAL_ZERO_ZERO,
    DIAL_ZERO_ENABLE,
    DIAL_ZERO_VERIFY,
} DialZeroState_e;

static CANCommInstance *shoot_can_comm;
/* 板间通信监测: 1 = 收到云台板 0x314 发射指令 */
volatile uint8_t comm_shoot_online = 0;
static Shoot_Ctrl_Cmd_s shoot_cmd_recv;
static Shoot_Upload_Data_s shoot_feedback_data;
static DMMotorInstance *dial;

/* 供 EmberProbe 监测: 拨盘实际转速 / 当前目标转速, 单位均为拨盘侧 °/s */
volatile float dial_speed_dps;
volatile float dial_speed_target_dps;
/* DM4340 MIT 反馈只给力矩; 电流按额定 9 N·m / 2.5 A = 3.6 N·m/A 估算 */
volatile float dial_torque_nm;
volatile float dial_current_a;
volatile uint32_t dial_feedback_cnt; /* DM 反馈帧计数, 用来确认 CAN 是否收到反馈 */
volatile uint32_t dial_tx_cnt;       /* 成功发出的 MIT 帧数, 用来确认发送任务在跑 */
volatile uint8_t dial_enabled;       /* DM 电机当前是否已使能 */
/* 拨盘使能链路诊断: VarScope 可直接读 */
volatile uint8_t dbg_dial_shoot_mode;   /* 底盘收到的 shoot_mode (应为 1=SHOOT_ON) */
volatile uint8_t dbg_dial_load_mode;    /* 底盘收到的 load_mode (4=LOAD_BURSTFIRE 才有动作) */
volatile uint8_t dbg_dial_synced_flag;  /* 是否已收到 DM4340 反馈并同步 */
volatile uint8_t dbg_dial_fault_flag;   /* dial_fault */
volatile uint8_t dbg_chassis_rc_online; /* 底盘板自带的遥控是否在线(为1会走 ShootRemoteSet 覆盖 0x314) */
volatile float   dbg_dial_position;     /* 4340 回读位置 rad */
volatile uint8_t dbg_dial_dm_state;     /* 4340 反馈状态字节(错误码, 0=正常) */
volatile uint8_t  dbg_dial_fault_reason; /* 最近一次 dial_fault 的原因: 0=无 1=反馈超时 2=回零验证失败 3=电机报故障 */
volatile float    dbg_dial_fault_pos;    /* 进入 dial_fault 时的拨盘位置 rad */
volatile uint16_t dbg_dial_fault_cnt;    /* 累计进入 dial_fault 的次数 */
volatile uint8_t  dbg_dial_zero_state;   /* 自动置零状态机当前状态 */
volatile uint16_t dbg_dial_zero_cnt;     /* 自动置零次数 */
#define DIAL_TORQUE_PER_AMP 3.6f

/* 拨盘状态 */
static uint8_t dial_synced;
static uint8_t dial_fault;
static float fault_t_ms;        /* 最近一次进入 dial_fault 的时刻 */
static uint8_t last_load_mode = 0xFFu;
static uint32_t fb_cnt_mark;
static float enable_time_ms = -1000.0f;
static float origin_rad;
static float target_rad;
static float target_vel_raw;

/* 自动置零状态机 */
static DialZeroState_e zero_state;
static float zero_t_ms;
static uint8_t pending_steps;

/* 单发/三发梯形轨迹(拨盘侧给参数, 内部换算到电机输出轴) */
static uint8_t traj_active;
static float traj_t0_ms;
static float traj_T;
static float traj_ta;
static float traj_vp;
static float traj_a;
static float traj_D;
static float traj_dir;
static float traj_start;
static float traj_goal;

static void TrajPlan(float start, float goal, float now_ms)
{
    traj_start = start;
    traj_goal = goal;
    float d = goal - start;
    traj_dir = (d >= 0.0f) ? 1.0f : -1.0f;
    traj_D = fabsf(d);

    if (traj_D < 1e-5f)
    {
        traj_active = 0;
        return;
    }

    float vmax = DIAL_TRAJ_VMAX_DPS * DEGREE_2_RAD / DIAL_RATIO;
    traj_a = DIAL_TRAJ_ACC_DPS2 * DEGREE_2_RAD / DIAL_RATIO;

    float tacc = vmax / traj_a;
    float dacc = 0.5f * traj_a * tacc * tacc;
    if (2.0f * dacc >= traj_D)
    {
        tacc = sqrtf(traj_D / traj_a);
        traj_vp = traj_a * tacc;
        traj_T = 2.0f * tacc;
    }
    else
    {
        traj_vp = vmax;
        traj_T = 2.0f * tacc + (traj_D - 2.0f * dacc) / vmax;
    }
    traj_ta = tacc;
    traj_t0_ms = now_ms;
    traj_active = 1;
}

static float TrajEval(float t, float *vel)
{
    float s, v;

    if (t <= 0.0f)
    {
        s = 0.0f;
        v = 0.0f;
    }
    else if (t < traj_ta)
    {
        s = 0.5f * traj_a * t * t;
        v = traj_a * t;
    }
    else if (t < (traj_T - traj_ta))
    {
        s = 0.5f * traj_a * traj_ta * traj_ta + traj_vp * (t - traj_ta);
        v = traj_vp;
    }
    else if (t < traj_T)
    {
        float td = traj_T - t;
        s = traj_D - 0.5f * traj_a * td * td;
        v = traj_a * td;
    }
    else
    {
        s = traj_D;
        v = 0.0f;
    }

    *vel = traj_dir * v;
    return traj_start + traj_dir * s;
}

static void DialEnable(float now_ms)
{
    dial_synced = 0;
    fb_cnt_mark = dial->feedback_cnt;
    enable_time_ms = now_ms;
    DMMotorSetMIT(dial, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f);
    DMMotorEnable(dial);
}

static void DialDisable(void)
{
    DMMotorStop(dial);
    DMMotorSetMIT(dial, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f);
    dial_synced = 0;
    zero_state = DIAL_ZERO_IDLE;
    pending_steps = 0;
    traj_active = 0;
    last_load_mode = 0xFFu;
}

/* 进入拨盘故障态: 记录原因/位置/次数; 之后 ProcessDial 会按 DIAL_FAULT_RETRY_MS 自动清错重试 */
static void DialFaultSet(float now_ms, uint8_t reason)
{
    dial_fault = 1;
    fault_t_ms = now_ms;
    dbg_dial_fault_reason = reason;
    dbg_dial_fault_pos = dial->measure.position;
    dbg_dial_fault_cnt++;
}

/* 以当前目标为基准走 steps 发; 接近量程边界时先自动置零 */
static void DialStartMove(uint8_t steps, float now_ms)
{
    float next = target_rad + (float)steps * ONE_BULLET_RAW_RAD;

    if (next > (DM_P_MAX - DIAL_REZERO_MARGIN_RAD) ||
        next < (DM_P_MIN + DIAL_REZERO_MARGIN_RAD))
    {
        dbg_dial_zero_cnt++;
        pending_steps = steps;
        zero_state = DIAL_ZERO_STOP;
        traj_active = 0;
        return;
    }

    target_rad = next;
    TrajPlan(dial->measure.position, target_rad, now_ms);
}

static void DialZeroUpdate(float now_ms)
{
    switch (zero_state)
    {
    case DIAL_ZERO_STOP:
        DMMotorStop(dial);
        zero_t_ms = now_ms;
        zero_state = DIAL_ZERO_ZERO;
        break;

    case DIAL_ZERO_ZERO:
        if (now_ms - zero_t_ms >= DIAL_REZERO_STOP_MS)
        {
            DMMotorZero(dial);
            zero_t_ms = now_ms;
            zero_state = DIAL_ZERO_ENABLE;
        }
        break;

    case DIAL_ZERO_ENABLE:
        if (now_ms - zero_t_ms >= DIAL_REZERO_ZERO_MS)
        {
            origin_rad = 0.0f;
            target_rad = 0.0f;
            DMMotorEnable(dial);
            zero_t_ms = now_ms;
            zero_state = DIAL_ZERO_VERIFY;
        }
        break;

    case DIAL_ZERO_VERIFY:
        if (now_ms - zero_t_ms >= DIAL_REZERO_ENABLE_MS)
        {
            if (fabsf(dial->measure.position) < DIAL_REZERO_VERIFY_RAD)
            {
                zero_state = DIAL_ZERO_IDLE;
                if (pending_steps > 0U)
                {
                    target_rad = (float)pending_steps * ONE_BULLET_RAW_RAD;
                    pending_steps = 0;
                    TrajPlan(dial->measure.position, target_rad, now_ms);
                }
            }
            else
            {
                DMMotorStop(dial);
                DialFaultSet(now_ms, 2);
                zero_state = DIAL_ZERO_IDLE;
                pending_steps = 0;
                traj_active = 0;
            }
        }
        break;

    default:
        zero_state = DIAL_ZERO_IDLE;
        break;
    }
}

static void ProcessDial(float now_ms)
{
    if (dial == NULL)
        return;

    uint8_t mode = (uint8_t)shoot_cmd_recv.load_mode;
    uint8_t has_motion = (mode == LOAD_1_BULLET || mode == LOAD_3_BULLET ||
                          mode == LOAD_BURSTFIRE || mode == LOAD_REVERSE);

    if (shoot_cmd_recv.shoot_mode == SHOOT_OFF)
    {
        DialDisable();
        dial_fault = 0;
        target_vel_raw = 0.0f;
        return;
    }

    if (dial_fault)
    {
        DMMotorStop(dial);
        target_vel_raw = 0.0f;
        /* 故障不锁死: 等一会儿清电机锁存故障、回到初始状态, 下次动作时重新使能 */
        if (now_ms - fault_t_ms >= DIAL_FAULT_RETRY_MS)
        {
            DMMotorClearError(dial);
            dial_fault = 0;
            DialDisable();
        }
        return;
    }

    /* 自动置零状态机优先: 回零过程自己会 停电机(0xFD)/写零点(0xFE)/使能(0xFC),
     * 必须放在下面"未使能就 DialEnable"之前, 否则刚停就被重新使能+重同步(把 zero_state 清回 IDLE),
     * 又会重新触发 DialStartMove -> 再次撞量程 -> 死循环 */
    if (zero_state != DIAL_ZERO_IDLE)
    {
        DialZeroUpdate(now_ms);
        DMMotorSetMIT(dial, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f);
        target_vel_raw = 0.0f;
        return;
    }

    /* 上电后只有收到动作指令才使能, LOAD_STOP 不接合电机 */
    if (dial->stop_flag != MOTOR_ENALBED)
    {
        if (!has_motion)
        {
            DMMotorSetMIT(dial, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f);
            target_vel_raw = 0.0f;
            return;
        }
        DialEnable(now_ms);
    }

    /* 等待启用后的第一帧反馈, 收到后以当前位置作为原点 */
    if (!dial_synced)
    {
        if (dial->feedback_cnt != fb_cnt_mark)
        {
            dial_synced = 1;
            origin_rad = dial->measure.position;
            target_rad = origin_rad;
            last_load_mode = 0xFFu;
            zero_state = DIAL_ZERO_IDLE;
            traj_active = 0;
        }
        else
        {
            if (now_ms - enable_time_ms > 500.0f)
                DialEnable(now_ms);
            target_vel_raw = 0.0f;
            return;
        }
    }

    /* 驱动器报故障(state>1: 过压/欠压/过流/过温/过载/超速等): 走故障自动重试 */
    if (dial->measure.state > 1U)
    {
        DialFaultSet(now_ms, 3);
        DialDisable();
        target_vel_raw = 0.0f;
        return;
    }

    /* 反馈超时 (回零流程在上面已提前返回, 不会误判) */
    if (now_ms - dial->last_fb_ms > DIAL_FB_TIMEOUT_MS)
    {
        DialFaultSet(now_ms, 1);
        DialDisable();
        target_vel_raw = 0.0f;
        return;
    }

    if (last_load_mode != mode)
    {
        switch (mode)
        {
        case LOAD_1_BULLET:
        {
            float base = (last_load_mode == LOAD_STOP) ? target_rad : dial->measure.position;
            target_rad = base;
            DialStartMove(1, now_ms);
            break;
        }
        case LOAD_3_BULLET:
            target_rad = dial->measure.position;
            DialStartMove(3, now_ms);
            break;
        case LOAD_STOP:
            /* 从单发/三发回来时保留目标跑完; 其它情况原地抱住 */
            if (last_load_mode != LOAD_1_BULLET && last_load_mode != LOAD_3_BULLET)
                target_rad = dial->measure.position;
            break;
        case LOAD_BURSTFIRE:
        case LOAD_REVERSE:
            traj_active = 0;
            break;
        default:
            break;
        }
        last_load_mode = mode;
    }

    if (zero_state != DIAL_ZERO_IDLE)
    {
        DMMotorSetMIT(dial, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f);
        target_vel_raw = 0.0f;
        return;
    }

    switch (mode)
    {
    case LOAD_STOP:
    case LOAD_1_BULLET:
    case LOAD_3_BULLET:
    {
        float pos_des = target_rad;
        float vel_des = 0.0f;

        if (traj_active)
        {
            float t = (now_ms - traj_t0_ms) * 0.001f;
            if (t >= traj_T)
            {
                pos_des = traj_goal;
                traj_active = 0;
            }
            else
            {
                pos_des = TrajEval(t, &vel_des);
            }
        }
        target_vel_raw = vel_des;
        DMMotorSetMIT(dial, pos_des, vel_des, DIAL_KP, DIAL_KD, 0.0f);
        break;
    }
    case LOAD_BURSTFIRE:
    {
        float dial_dps = shoot_cmd_recv.shoot_rate * ONE_BULLET_DIAL_DEG;
        target_vel_raw = DialDegToRawRad(dial_dps);
        /* 连续转动用速度模式: Kp=0, 只留阻尼, 避免位置累计到量程边界 */
        DMMotorSetMIT(dial, 0.0f, target_vel_raw, 0.0f, DIAL_KD, 0.0f);
        break;
    }
    case LOAD_REVERSE:
        target_vel_raw = DialDegToRawRad(-DIAL_REVERSE_DPS);
        DMMotorSetMIT(dial, 0.0f, target_vel_raw, 0.0f, DIAL_KD, 0.0f);
        break;
    default:
        target_vel_raw = 0.0f;
        DMMotorSetMIT(dial, target_rad, 0.0f, DIAL_KP, DIAL_KD, 0.0f);
        break;
    }
}

/* ============================ 遥测与上传 ============================ */
#define SHOOT_UPLOAD_PERIOD_MS 10.0f
static float shoot_upload_last_ms;

static void ShootUploadMaybe(float now_ms)
{
    if (now_ms - shoot_upload_last_ms < SHOOT_UPLOAD_PERIOD_MS)
        return;
    shoot_upload_last_ms = now_ms;
    CANCommSend(shoot_can_comm, (uint8_t *)&shoot_feedback_data);
}

static void UpdateFeedback(void)
{
    dial_speed_target_dps = RawRadToDialDeg(target_vel_raw);
    if (dial == NULL)
    {
        dial_speed_dps = 0.0f;
        dial_torque_nm = 0.0f;
        dial_current_a = 0.0f;
        dial_feedback_cnt = 0;
        dial_tx_cnt = 0;
        dial_enabled = 0;
        return;
    }
    dial_feedback_cnt = dial->feedback_cnt;
    dial_tx_cnt = dial->tx_cnt;
    dial_enabled = (dial->stop_flag == MOTOR_ENALBED) ? 1u : 0u;
    dial_speed_dps = RawRadToDialDeg(dial->measure.velocity);
    dial_torque_nm = dial->measure.torque;
    dial_current_a = dial->measure.torque / DIAL_TORQUE_PER_AMP;
    shoot_feedback_data.loader_angle = RawRadToDialDeg(dial->measure.position - origin_rad);
    shoot_feedback_data.loader_speed = dial_speed_dps;
    /* DM 没有直接的电流反馈, 这里填输出轴力矩(N·m) */
    shoot_feedback_data.loader_current = dial->measure.torque;
}

static uint8_t drum_rtt_buf[1024];
static float drum_rtt_frame[8];
static uint8_t drum_rtt_inited;

static void DrumRttSend(void)
{
    if (!drum_rtt_inited)
    {
        SEGGER_RTT_ConfigUpBuffer(1, "Drum", drum_rtt_buf, sizeof(drum_rtt_buf),
                                  SEGGER_RTT_MODE_NO_BLOCK_SKIP);
        drum_rtt_inited = 1;
    }

    float pos_rad = (dial == NULL) ? 0.0f : dial->measure.position;
    float vel_rad = (dial == NULL) ? 0.0f : dial->measure.velocity;
    float torque = (dial == NULL) ? 0.0f : dial->measure.torque;

    drum_rtt_frame[0] = RawRadToDialDeg(pos_rad - origin_rad); /* 拨盘相对角度, ° */
    drum_rtt_frame[1] = RawRadToDialDeg(vel_rad);              /* 拨盘转速, °/s */
    drum_rtt_frame[2] = torque;                                /* 力矩, N·m */
    drum_rtt_frame[3] = RawRadToDialDeg(target_rad - origin_rad); /* 目标角度, ° */
    drum_rtt_frame[4] = RawRadToDialDeg(target_vel_raw);       /* 目标转速, °/s */
    drum_rtt_frame[5] = (float)shoot_cmd_recv.load_mode;
    drum_rtt_frame[6] = (float)zero_state;
    ((uint32_t *)drum_rtt_frame)[7] = 0x7F800000u;

    SEGGER_RTT_Write(1, drum_rtt_frame, sizeof(drum_rtt_frame));
}

#ifdef CHASSIS_BOARD
static float single_shot_end_ms;
static uint8_t dial_trigger_last;

static void ShootRemoteSet(float now_ms)
{
    uint8_t trig = (rc_dial < -500) ? 1u : 0u;/* CH5 拨轮 < -500 触发单发 */

    shoot_cmd_recv.shoot_mode = SHOOT_ON;
    shoot_cmd_recv.friction_mode = FRICTION_OFF;
    shoot_cmd_recv.load_mode = LOAD_STOP;

    if (trig && !dial_trigger_last)
        single_shot_end_ms = now_ms + 700.0f; /* 单发保持时间 */
    dial_trigger_last = trig;

    if (now_ms < single_shot_end_ms)
        shoot_cmd_recv.load_mode = LOAD_1_BULLET;
}
#endif

void ShootInit()
{
    CAN_Init_Config_s dial_can_config = {
        .can_handle = &hcan2,
        .tx_id =  0x003,
        .rx_id = 0x013,
    };
    dial = DMMotorInit(&dial_can_config);

    CANComm_Init_Config_s shoot_comm_conf = {
        .can_config = {
            .can_handle = &hcan1,
            .tx_id = 0x313,
            .rx_id = 0x314,
        },
        .recv_data_len = sizeof(Shoot_Ctrl_Cmd_s),
        .send_data_len = sizeof(Shoot_Upload_Data_s),
        .daemon_count = 10,
    };
    shoot_can_comm = CANCommInit(&shoot_comm_conf);
}

void ShootTask()
{
    float now_ms = DWT_GetTimeline_ms();

#ifdef CHASSIS_BOARD
    if (RemoteControlIsOnline())
    {
        ShootRemoteSet(now_ms);
    }
    else
#endif
    {
        comm_shoot_online = CANCommIsOnline(shoot_can_comm);
        if (comm_shoot_online)
            shoot_cmd_recv = *(Shoot_Ctrl_Cmd_s *)CANCommGet(shoot_can_comm);
        else
        {
            shoot_cmd_recv.shoot_mode = SHOOT_OFF;
            shoot_cmd_recv.load_mode = LOAD_STOP;
        }
    }

    dbg_chassis_rc_online = RemoteControlIsOnline();
    dbg_dial_shoot_mode = (uint8_t)shoot_cmd_recv.shoot_mode;
    dbg_dial_load_mode = (uint8_t)shoot_cmd_recv.load_mode;
    dbg_dial_synced_flag = dial_synced;
    dbg_dial_fault_flag = dial_fault;
    dbg_dial_zero_state = (uint8_t)zero_state;
    if (dial != NULL)
    {
        dbg_dial_position = dial->measure.position;
        dbg_dial_dm_state = dial->measure.state;
    }

    ProcessDial(now_ms);
    UpdateFeedback();
    DrumRttSend();
    ShootUploadMaybe(now_ms);
}
