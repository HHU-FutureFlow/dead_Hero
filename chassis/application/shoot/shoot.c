#include "shoot.h"
#include "robot_def.h"
#include "remote_control.h"
#include "dmmotor.h"
#include "can_comm.h"
#include "general_def.h"
#include "bsp_dwt.h"
#include "SEGGER_RTT.h"

#include <math.h>

/* ============================ DM4340 拨盘 ============================ */
/* 数值直接写在各函数里, 不设宏:
 *   MIT 增益 KP=30 N·m/rad, KD=0.98 N·m/(rad/s)   (kp 15→30: 轨迹走完还差 ~11° 时 2.9 N·m 拉不动)
 *   单发梯形 VMAX=200°/s, ACC=20000°/s² → 60° 的 T≈0.31 s (匀速段 1°~59° 恒 200°/s)
 *   反转 180°/s; 反馈超时 200 ms; 量程余量 2 rad; 回零校验 1 rad; 故障重试 500 ms
 *   6 槽 → 一格 60°; DM4340 直连(减速比 1, 方向 1) */

/* 拨盘侧角度/速度 <-> 电机输出轴 rad/rad/s (直连: 比例 1, 方向 1) */
static float DialDegToRawRad(float deg)
{
    return deg * DEGREE_2_RAD;
}

static float RawRadToDialDeg(float rad)
{
    return rad * RAD_2_DEGREE;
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
/* [2026-12-26 预顶] 拨盘角度, 单位 °:
 *   dbg_dial_angle_deg        = dial->measure.position 换算的绝对角 (DM4340 自身零点)
 *   dbg_dial_angle_mod60_deg  = 对 60° 取模 (0~60) —— 6 槽所以"小定心相位"看这个
 * 上电后(拨盘静止)读这个数 → 就是"小定心位置"的角度 */
volatile float   dbg_dial_angle_deg;
volatile float   dbg_dial_angle_mod60_deg;
/* [2026-12-26 上电预顶] 正转到"下一个小定心角": 本次要转的度数(°) / 是否已完成 */
volatile float   dbg_dial_preload_deg;
volatile uint8_t dbg_dial_preload_done;
volatile uint8_t dbg_dial_dm_state;     /* 4340 反馈状态字节(错误码, 0=正常) */
volatile uint8_t  dbg_dial_fault_reason; /* 最近一次 dial_fault 的原因: 0=无 1=反馈超时 2=回零验证失败 3=电机报故障 */
volatile float    dbg_dial_fault_pos;    /* 进入 dial_fault 时的拨盘位置 rad */
volatile uint16_t dbg_dial_fault_cnt;    /* 累计进入 dial_fault 的次数 */
volatile uint8_t  dbg_dial_zero_state;   /* 自动置零状态机当前状态 */
volatile uint16_t dbg_dial_zero_cnt;     /* 自动置零次数 */
volatile uint16_t dbg_dial_stall_cnt;    /* [1231] 卡滞(有目标但 250ms 几乎不动) → 放弃当前目标 的次数 */

/* 拨盘状态 */
static uint8_t dial_synced;
static uint8_t dial_fault;
static float fault_t_ms;        /* 最近一次进入 dial_fault 的时刻 */
static uint8_t last_load_mode = 0xFFu;
static uint8_t dial_stalling;      /* [1231] 卡滞检测: 正在计时 */
static float   dial_stall_t0_ms;   /* [1231] 卡滞开始时刻 */
static uint32_t fb_cnt_mark;
static float enable_time_ms = -1000.0f;
static float origin_rad;
static float target_rad;
static float target_vel_raw;
/* [1230] 连发(480°/s 速度模式) → LOAD_STOP 时的"阻尼刹车"标志:
 *   刚停火那一拍不能直接拿"触发瞬间的读数"当位置目标 —— 拨盘惯性会冲过它, 位置环再把拨盘拉回来 → 肉眼看到"反转一下".
 *   置 1 后用 Kp=0 纯阻尼把速度刹到 ~0, 停稳才把 target_rad 设成当前读数做位置保持. */
static uint8_t burst_stopping;

/* 自动置零状态机 */
static DialZeroState_e zero_state;
static float zero_t_ms;
static float pending_deg; /* [1231] 待走角度(度): 自动置零完成后要走的量 (steps*60 或 210) */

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

/* ===== 上电预顶: 代码留着但已关闭 (下面两个 if 里的 0 就是开关, 改 1 = 上电后正转到"下一个小定心角"停住) =====
 * 小定心相位 10.76723° (上电实测 −49.23277° 对 60° 取模); 死区 ±2°; 停稳判据 |ω|<5°/s 连续 20 拍 (100ms) */
static uint8_t preload_done;               /* 本次使能后预顶已完成 */
static uint8_t preload_started;            /* 预顶轨迹已发出 */
static uint16_t preload_still_cnt;         /* 防抖计数: 连续"停稳"的拍数 */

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

    float vmax = 200.0f * DEGREE_2_RAD;
    traj_a = 20000.0f * DEGREE_2_RAD;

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
    pending_deg = 0.0f;
    traj_active = 0;
    last_load_mode = 0xFFu;
    /* 下次使能重新做上电预顶 */
    preload_done = 0;
    preload_started = 0;
    preload_still_cnt = 0;
    burst_stopping = 0;
}

/* 进入拨盘故障态: 记录原因/位置/次数; 之后 ProcessDial 会按 500 ms 自动清错重试 */
static void DialFaultSet(float now_ms, uint8_t reason)
{
    dial_fault = 1;
    fault_t_ms = now_ms;
    dbg_dial_fault_reason = reason;
    dbg_dial_fault_pos = dial->measure.position;
    dbg_dial_fault_cnt++;
}

/* [1231] 以当前目标(target_rad)为基准往前再走 deg 度 (梯形轨迹同单发, 200°/s); 接近量程边界时先自动置零.
 *   单发/三发: deg = steps*60°; 自瞄档 SwD 预转: deg=210°. */
static void DialStartMoveDeg(float deg, float now_ms)
{
    float next = target_rad + DialDegToRawRad(deg);

    if (next > (DM_P_MAX - 2.0f) ||
        next < (DM_P_MIN + 2.0f))
    {
        dbg_dial_zero_cnt++;
        pending_deg = deg;
        zero_state = DIAL_ZERO_STOP;
        traj_active = 0;
        return;
    }

    target_rad = next;
    dial_stalling = 0;   /* [1231] 新目标: 卡滞计时清零 */
    TrajPlan(dial->measure.position, target_rad, now_ms);
}

/* 以当前目标为基准走 steps 发; 接近量程边界时先自动置零 */
static void DialStartMove(uint8_t steps, float now_ms)
{
    DialStartMoveDeg((float)steps * 60.0f, now_ms);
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
        /* [1231] 置零状态机三处延时 30/60/40 ms (原 120/200/150 = 470ms → 130ms):
         *   拨盘置零时基本静止, "等停稳"的余量砍掉大半. */
        if (now_ms - zero_t_ms >= 30.0f)
        {
            DMMotorZero(dial);
            zero_t_ms = now_ms;
            zero_state = DIAL_ZERO_ENABLE;
        }
        break;

    case DIAL_ZERO_ENABLE:
        if (now_ms - zero_t_ms >= 60.0f)
        {
            origin_rad = 0.0f;
            target_rad = 0.0f;
            DMMotorEnable(dial);
            zero_t_ms = now_ms;
            zero_state = DIAL_ZERO_VERIFY;
        }
        break;

    case DIAL_ZERO_VERIFY:
        if (now_ms - zero_t_ms >= 40.0f)
        {
            if (fabsf(dial->measure.position) < 1.0f)
            {
                zero_state = DIAL_ZERO_IDLE;
                if (pending_deg > 0.0f)
                {
                    target_rad = DialDegToRawRad(pending_deg);
                    pending_deg = 0.0f;
                    TrajPlan(dial->measure.position, target_rad, now_ms);
                }
            }
            else
            {
                DMMotorStop(dial);
                DialFaultSet(now_ms, 2);
                zero_state = DIAL_ZERO_IDLE;
                pending_deg = 0.0f;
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
                          mode == LOAD_BURSTFIRE || mode == LOAD_REVERSE || mode == LOAD_PRETURN);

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
        if (now_ms - fault_t_ms >= 500.0f)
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

    /* 上电后只有收到动作指令才使能, LOAD_STOP 不接合电机
     * [2026-12-26] 例外: 上电预顶(到小定心角)还没做 → SHOOT_ON 就直接使能, 不用等动作指令 */
    {
        uint8_t want_preload = 0 && (shoot_cmd_recv.shoot_mode == SHOOT_ON) && (preload_done == 0);
        if (dial->stop_flag != MOTOR_ENALBED)
        {
            if (!has_motion && !want_preload)
            {
                DMMotorSetMIT(dial, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f);
                target_vel_raw = 0.0f;
                return;
            }
            DialEnable(now_ms);
        }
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
            burst_stopping = 0;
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
    if (now_ms - dial->last_fb_ms > 200.0f)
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
            burst_stopping = 0;
            float base = (last_load_mode == LOAD_STOP) ? target_rad : dial->measure.position;
            /* [1231] 防 target 累积: 拨盘还没追上上一条目标 (差 > 70°) → 这条先丢, 不 +60.
             *   数据(plzzz): 每发实际只走 ~48° → target 越攒越多 → 9.34s 撞 10.5 rad 触发自动置零. */
            if ((base - dial->measure.position) > DialDegToRawRad(70.0f))
                break;
            target_rad = base;
            DialStartMove(1, now_ms);
            break;
        }
        case LOAD_3_BULLET:
            burst_stopping = 0;
            target_rad = dial->measure.position;
            DialStartMove(3, now_ms);
            break;
        case LOAD_PRETURN:
        {
            /* [1231] 自瞄档 SwD 下: 拨盘预转 210° — 从当前位置走固定角度梯形
             *   (200°/s → ~1.06 s), 到位停住; 松开 SwD → LOAD_STOP 保持; 再拨一次再转 210°. */
            burst_stopping = 0;
            target_rad = dial->measure.position;
            DialStartMoveDeg(210.0f, now_ms);
            break;
        }
        case LOAD_STOP:
            /* [1230] 从连发/反转(速度模式)回来: 不要立即位置抱住 → 先走阻尼刹车 (见 LOAD_STOP 控制分支) */
            burst_stopping = (last_load_mode == LOAD_BURSTFIRE || last_load_mode == LOAD_REVERSE) ? 1u : 0u;
            /* 从单发/三发回来时保留目标跑完; 其它情况原地抱住 */
            if (last_load_mode != LOAD_1_BULLET && last_load_mode != LOAD_3_BULLET)
                target_rad = dial->measure.position;
            break;
        case LOAD_BURSTFIRE:
        case LOAD_REVERSE:
            traj_active = 0;
            burst_stopping = 0;
            break;
        default:
            burst_stopping = 0;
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

    /* ==== 上电预顶 (2026-12-26): 正转到下一个"小定心"相位, 不反转 ====
     *   相位 = (当前角 mod 60) → 差 delta = (10.76723 − phase) mod 60 ∈ (0,60)  → 只往前走
     *   到位后 preload_done=1; 之后的单发照常 +60° (小定心 → 下一槽小定心)
     *   ⚠ 不用绝对角比较: 360→−360 这种回绕只是 ±6×60, mod 60 后相位不变 */
    if (0 && !preload_done && mode == LOAD_STOP && shoot_cmd_recv.shoot_mode == SHOOT_ON)
    {
        if (!preload_started)
        {
            /* --- 防抖: 先确认拨盘停稳 (|ω| < 5°/s 连续 20 拍) 再算相位差 --- */
            if (fabsf(RawRadToDialDeg(dial->measure.velocity)) < 5.0f)
            {
                if (preload_still_cnt < 1000U)
                    preload_still_cnt++;
            }
            else
            {
                preload_still_cnt = 0;
            }

            if (preload_still_cnt >= 20U)
            {
                float cur_deg = RawRadToDialDeg(dial->measure.position);
                float ph = fmodf(cur_deg, 60.0f);
                if (ph < 0.0f)
                    ph += 60.0f;                    /* 0~60 */
                float delta = 10.76723f - ph;
                if (delta < 0.0f)
                    delta += 60.0f;                 /* 只取正向(打弹方向), 不反转 */
                if (delta < 2.0f || delta > (60.0f - 2.0f))
                {
                    preload_done = 1;               /* 已在 小定心 (死区内) → 不动 */
                    dbg_dial_preload_deg = 0.0f;
                }
                else
                {
                    float next_rad = dial->measure.position + DialDegToRawRad(delta);
                    if (next_rad > (DM_P_MAX - 2.0f) ||
                        next_rad < (DM_P_MIN + 2.0f))
                    {
                        /* 快撞量程: 先走自动置零; 归零后位置=0 → 下一拍从 0 重新算 delta */
                        pending_deg = 0.0f;
                        zero_state = DIAL_ZERO_STOP;
                        traj_active = 0;
                        preload_started = 0;
                        preload_still_cnt = 0;
                    }
                    else
                    {
                        target_rad = next_rad;
                        TrajPlan(dial->measure.position, target_rad, now_ms);
                        preload_started = 1;
                        dbg_dial_preload_deg = delta;
                    }
                }
            }
        }
        else if (!traj_active)
        {
            preload_done = 1;                       /* 预顶轨迹走完 */
        }
    }
    dbg_dial_preload_done = preload_done;

    switch (mode)
    {
    case LOAD_STOP:
    case LOAD_1_BULLET:
    case LOAD_3_BULLET:
    case LOAD_PRETURN: /* [1231] 预转 210°: 同单发一样走梯形轨迹 (traj_active) */
    {
        /* [1230] 连发停火: 拨盘当时 480°/s(速度模式), 若立刻用"停火瞬间的读数"做位置目标, 惯性会冲过头,
         * 位置环再把它拉回来 → 肉眼就是"拨盘反转一下".
         * 改成: 先 Kp=0 纯阻尼 (只留 Kd) 把速度刹到 ~0; 停稳后 target_rad = 当前位置 → 再做位置保持. */
        if (burst_stopping && !traj_active)
        {
            if (fabsf(RawRadToDialDeg(dial->measure.velocity)) > 3.0f)
            {
                target_vel_raw = 0.0f;
                DMMotorSetMIT(dial, 0.0f, 0.0f, 0.0f, 0.98f, 0.0f);
                break;
            }
            burst_stopping = 0;
            target_rad = dial->measure.position; /* 停稳的位置作为保持目标 */
        }

        float pos_des = target_rad;
        float vel_des = 0.0f;
        float tau_ff = 0.0f;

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
                /* [1231] 转矩前馈 τ_ff = 0.5·v_des + 0.015·a_des
                 *   0.5 N·m/(rad/s): 200°/s 时 ≈1.7 N·m (原来只有 kd·(v_des−v) ≈ 3.4 N·m)
                 *   0.015 N·m/(rad/s²) ≈ 惯量 J: 加速段(349 rad/s²) ≈5.2 N·m, 仅前/后 10 ms 有 a
                 *   按量级估的保守初值(未实测标定); MIT 力矩上限 ±28 N·m */
                tau_ff = 0.5f * vel_des;
                if (t < traj_ta)
                    tau_ff += traj_dir * 0.015f * traj_a;
                else if (t > (traj_T - traj_ta))
                    tau_ff -= traj_dir * 0.015f * traj_a;
            }
        }
        target_vel_raw = vel_des;
        DMMotorSetMIT(dial, pos_des, vel_des, 30.0f, 0.98f, tau_ff);

        /* [1231] 卡滞检测/自恢复: 有目标(误差>15°) 但拨盘 250ms 几乎不动 (|v|<5°/s) → 判为卡住/堵转:
         *   放弃这个目标 (target_rad = 当前位置, traj_active=0) → 下一条单发从当前位置重新起步;
         *   不然 target 越推越远 (lead 保护还会把后面的单发全丢掉) → 一直卡死.
         *   数据(ssswww): 16.8~19.1s 拨盘停在 ~190°, 目标 245°/305° (误差 55°+), 2.3s 没动, 后面 4 条单发被丢. */
        if (fabsf(RawRadToDialDeg(target_rad - dial->measure.position)) > 15.0f &&
            fabsf(RawRadToDialDeg(dial->measure.velocity)) < 5.0f)
        {
            if (!dial_stalling)
            {
                dial_stalling = 1;
                dial_stall_t0_ms = now_ms;
            }
            else if (now_ms - dial_stall_t0_ms > 250.0f)
            {
                target_rad = dial->measure.position;
                traj_active = 0;
                dial_stalling = 0;
                dbg_dial_stall_cnt++;
            }
        }
        else
        {
            dial_stalling = 0;
        }
        break;
    }
    case LOAD_BURSTFIRE:
    {
        /* [1230] 量程保护: 速度模式没有位置量程检查 —— 每发 60°, 从 −49° 起打 ~12 发(连发 ~1.6s)
         * 就把 DM4340 的 ±12.5 rad(=±716°) 位置跑满 → DM 报位置超限(state>1) → DialFault 重试 →
         * 使能/位置保持/速度模式在边界上打架 → 现象"拨盘正转反转交替".
         * 照 DialStartMove 的做法: 快到边界(余量 2 rad) → 先自动置零(0xFE),
         * 置零后位置=0, 继续连发; 置零期间(DialZeroUpdate)停 0.5s 左右, 完事自动恢复. */
        if (dial->measure.position > (DM_P_MAX - 2.0f) ||
            dial->measure.position < (DM_P_MIN + 2.0f))
        {
            dbg_dial_zero_cnt++;
            pending_deg = 0.0f;
            zero_state = DIAL_ZERO_STOP;
            traj_active = 0;
            target_vel_raw = 0.0f;
            DMMotorSetMIT(dial, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f);
            break;
        }
        float dial_dps = shoot_cmd_recv.shoot_rate * 60.0f;
        target_vel_raw = DialDegToRawRad(dial_dps);
        /* 连续转动用速度模式: Kp=0, 只留阻尼, 避免位置累计到量程边界; [1231] 加同样的速度前馈 (0.5·v) */
        DMMotorSetMIT(dial, 0.0f, target_vel_raw, 0.0f, 0.98f, 0.5f * target_vel_raw);
        break;
    }
    case LOAD_REVERSE:
        /* [1230] 反转(速度模式)同样做量程保护, 防止跑出 ±12.5 rad */
        if (dial->measure.position > (DM_P_MAX - 2.0f) ||
            dial->measure.position < (DM_P_MIN + 2.0f))
        {
            dbg_dial_zero_cnt++;
            pending_deg = 0.0f;
            zero_state = DIAL_ZERO_STOP;
            traj_active = 0;
            target_vel_raw = 0.0f;
            DMMotorSetMIT(dial, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f);
            break;
        }
        target_vel_raw = DialDegToRawRad(-180.0f);
        DMMotorSetMIT(dial, 0.0f, target_vel_raw, 0.0f, 0.98f, 0.0f);
        break;
    default:
        target_vel_raw = 0.0f;
        DMMotorSetMIT(dial, target_rad, 0.0f, 30.0f, 0.98f, 0.0f);
        break;
    }
}

/* ============================ 遥测与上传 ============================ */
static float shoot_upload_last_ms;

static void ShootUploadMaybe(float now_ms)
{
    if (now_ms - shoot_upload_last_ms < 10.0f)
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
    dial_current_a = dial->measure.torque / 3.6f;   /* 3.6 N·m/A: 额定 9 N·m / 2.5 A 估算 */
    shoot_feedback_data.loader_angle = RawRadToDialDeg(dial->measure.position - origin_rad);
    shoot_feedback_data.loader_speed = dial_speed_dps;
    /* DM 没有直接的电流反馈, 这里填输出轴力矩(N·m) */
    shoot_feedback_data.loader_current = dial->measure.torque;
    /* [1231] 底盘拨盘状态回传 (0x313 → 云台板, 单板诊断用) */
    shoot_feedback_data.dial_load_mode = dbg_dial_load_mode;
    shoot_feedback_data.dial_zero_state = (uint8_t)zero_state;
    shoot_feedback_data.dial_zero_cnt = (uint8_t)dbg_dial_zero_cnt;
    shoot_feedback_data.dial_fault_cnt = (uint8_t)dbg_dial_fault_cnt;
    shoot_feedback_data.dial_fault_reason = dbg_dial_fault_reason;
    shoot_feedback_data.dial_dm_state = dial->measure.state;
    shoot_feedback_data.dial_stall_cnt = (uint8_t)dbg_dial_stall_cnt;
    shoot_feedback_data.dial_speed_target_dps = (int16_t)dial_speed_target_dps;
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
            .rx_id = 0x103, /* [1228] 0x314 → 0x103 (云台板 shoot.c 同步改; 板间报文 0x1xx 优先于电机帧) */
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
        /* 拨盘角度(°): 绝对角 + 对 60° 取模(小定心相位) */
        dbg_dial_angle_deg = RawRadToDialDeg(dial->measure.position);
        float m60 = fmodf(dbg_dial_angle_deg, 60.0f);
        if (m60 < 0.0f)
            m60 += 60.0f;
        dbg_dial_angle_mod60_deg = m60;
    }
    else
    {
        dbg_dial_angle_deg = 0.0f;
        dbg_dial_angle_mod60_deg = 0.0f;
    }

    ProcessDial(now_ms);
    UpdateFeedback();
    DrumRttSend();
    ShootUploadMaybe(now_ms);
}
