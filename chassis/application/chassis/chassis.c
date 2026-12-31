#include "chassis.h"
#include "robot_def.h"
#include "chassis_feedforward.h"
#include "power_control.h"
#include "n630.h"
#include "super_cap.h"
#include "message_center.h"
#include "referee_task.h"

#include "general_def.h"
#include "bsp_dwt.h"
#include "referee_UI.h"
#include "arm_math.h"

#define HALF_WHEEL_BASE (WHEEL_BASE / 2.0f)
#define HALF_TRACK_WIDTH (TRACK_WIDTH / 2.0f)

#if CHASSIS_USE_N630_VESC
static N630MotorInstance *motor_lf, *motor_rf, *motor_lb, *motor_rb;
#else
static DJIMotorInstance *motor_lf, *motor_rf, *motor_lb, *motor_rb;
#endif

#ifdef CHASSIS_BOARD
#include "can_comm.h"
#include "ins_task.h"
static CANCommInstance *chasiss_can_comm;
attitude_t *Chassis_IMU_data;
#endif

#ifdef ONE_BOARD
static Publisher_t *chassis_pub;
static Subscriber_t *chassis_sub;
#endif

static Chassis_Ctrl_Cmd_s chassis_cmd_recv;
static Chassis_Upload_Data_s chassis_feedback_data;
static PIDInstance buffer_PID;
static referee_info_t *referee_data;
static Referee_Interactive_info_t ui_data;
static SuperCapInstance *cap;
static float chassis_vx, chassis_vy;
static float vt_lf, vt_rf, vt_lb, vt_rb;
static float target_lf, now_lf, output_lf;

// Standalone debug symbols for VarScope.
volatile float chassis_debug_recv_vx;
volatile float chassis_debug_recv_vy;
volatile float chassis_debug_recv_offset_angle;
volatile float chassis_debug_recv_wz;
/* [1228] 板间控制帧(0x100) 在线标志 / 掉线累计计数(每次掉线拍的累加, 看是否在涨) */
volatile uint8_t dbg_chassis_cmd_online;
volatile uint32_t dbg_chassis_cmd_lost_cnt;
volatile float chassis_debug_wz;
volatile float chassis_debug_cos_theta;
volatile float chassis_debug_sin_theta;
volatile float chassis_debug_vx;
volatile float chassis_debug_vy;
volatile float chassis_debug_vt_lf;
volatile float chassis_debug_vt_rf;
volatile float chassis_debug_vt_lb;
volatile float chassis_debug_vt_rb;
volatile float chassis_debug_motor_ref_lf;
volatile float chassis_debug_motor_ref_rf;
volatile float chassis_debug_motor_ref_lb;
volatile float chassis_debug_motor_ref_rb;
volatile float chassis_debug_motor_speed_lf;
volatile float chassis_debug_motor_speed_rf;
volatile float chassis_debug_motor_speed_lb;
volatile float chassis_debug_motor_speed_rb;
/* 力控底盘: 四轮电流前馈输出 (VarScope 直读) */
volatile float chassis_debug_ff_lf;
volatile float chassis_debug_ff_rf;
volatile float chassis_debug_ff_lb;
volatile float chassis_debug_ff_rb;
/* 小陀螺力控 (2026-12-28): VR6 小陀螺目标(°/s, 规划前) / 规划出的角加速度(°/s², 给 ForceResolve) */
volatile float chassis_debug_rotate_wz;
volatile float chassis_debug_spin_acc;
/* ForceResolve 给的 4 轮转动惯量前馈 (counts) — 调试看 */
volatile float chassis_debug_spin_ff_lf;
volatile float chassis_debug_spin_ff_rf;
volatile float chassis_debug_spin_ff_lb;
volatile float chassis_debug_spin_ff_rb;

/* ==== 直行纠偏 v2 (2026-12-26): "航向保持 + 阻尼" ====
 * 平移档(CHASSIS_NO_FOLLOW)时: 云台被 yaw 环定住 → offset 的变化就是底盘在偏航.
 * 起步时记下 offset 当期望航向 offset_ref; 跑动中:
 *     e    = offset − offset_ref               航向偏差 (°)
 *     rate = d(offset)/dt 的一阶低通            偏航角速度 (°/s, 1° 量化 → 需低通)
 *     wz  += KP·e + KD·rate                      (符号: +wz 使 offset 降)
 *   · P 项(航向保持): 偏一点就拉, 平衡在 e = 自然漂移率/KP → "偏 1~2° 就停住"
 *   · D 项(阻尼): 压住转速, 减小超调/来回摆
 * 门控:
 *   · 只在 NO_FOLLOW + 平移时生效; 停车/换档 → 清 rate, 下次起步重新取基准
 *   · |rate| ≥ RATE_MAX (在转云台) → 不纠偏, 基准重新对齐当前 offset
 *   · |e| > E_MAX (偏很多) → 认为是你有意转云台, 基准重新对齐
 *   · 输出限幅 ±CORR_MAX; 单拍 |Δoffset| > DOFF_MAX 当脏数据丢弃
 * ⚠ 不能按"速率"判脏数据: offset 1° 量化 @200Hz → 正常跳 1° 的瞬时速率就是 200°/s
 *   (曾用 RAW_MAX=120°/s → 把正常信号全滤没了, wz 恒 0, 纠偏失效)
 * 若实测"越纠越转" → 把 YAW_CORR_SIGN 改 -1.0. */
#define YAW_CORR_SIGN        (+1.0f)
/* [2026-12-28 第一版] 高速档 (CHASSIS_RC_MAX_SPEED=1980) 实测: 前进时 offset 0→−23°, yaw_rate 峰值 −31°/s;
 * 原门限 RATE_MAX=8 → 每拍都被当"在转云台"重置(e=0), 纠偏最多只剩 CORR_MAX=4°/s → 等于没纠。
 * 第一版改完测 500/1000/1500: 纠偏生效了, 但 1500 档仍有残余(前 峰9° 停−4~−5; vy<0 峰12° 停+7~+8),
 * 峰值 err 12° / rate 24°/s / corr 16.5°/s → 是 P 太小(KP=1 → e≈corr 平衡)且门限余量不大.
 * [2026-12-28 第二版] KP 1→2 (残余约减半), KD 0.25→0.4 (阻尼), CORR_MAX 20→30, 门限 30°/45° 留高速余量.
 * (再往上到 1800~2000: 按实测比例 err 会到 ~16、rate ~32 → 30/45 的门限还兜得住) */
#define YAW_HOLD_KP          2.0f    /* 航向保持 P: wz(°/s) = KP × (offset−ref)(°)  (1.0→2.0) */
#define YAW_HOLD_KD          0.40f   /* 阻尼 D: wz += KD × rate(°/s)  (0.25→0.40) */
#define YAW_HOLD_E_MAX       30.0f   /* |e| 超这个 → 当作有意转向, 重新取基准 (25→30) */
#define YAW_CORR_RATE_MAX    45.0f   /* |rate| 超这个 → 当作在转云台, 不补 (35→45) */
#define YAW_CORR_V_MIN       30.0f   /* |vx|+|vy| 超这个 (mm/s) 才补 */
#define YAW_CORR_TAU         0.20f   /* 速率一阶低通时间常数 (s) */
#define YAW_CORR_MAX         30.0f   /* 纠偏量限幅 ±°/s (20→30) */
#define YAW_CORR_DOFF_MAX    2.0f    /* 单拍 |Δoffset| 超这个 → 当脏数据丢弃该拍 */
/* VarScope: offset 变化率估计(°/s) / 本拍加到 wz 的纠偏量(°/s) / 航向偏差(°) */
volatile float chassis_debug_yaw_rate;
volatile float chassis_debug_yaw_corr;
volatile float chassis_debug_yaw_err;

static void UpdateChassisDebugData()
{
    chassis_debug_wz = chassis_cmd_recv.wz;
    chassis_debug_cos_theta = arm_cos_f32(chassis_cmd_recv.offset_angle * DEGREE_2_RAD);
    chassis_debug_sin_theta = arm_sin_f32(chassis_cmd_recv.offset_angle * DEGREE_2_RAD);
    chassis_debug_vx = chassis_vx;
    chassis_debug_vy = chassis_vy;
    chassis_debug_vt_lf = vt_lf;
    chassis_debug_vt_rf = vt_rf;
    chassis_debug_vt_lb = vt_lb;
    chassis_debug_vt_rb = vt_rb;
    chassis_debug_motor_ref_lf = motor_lf->motor_controller.pid_ref;
    chassis_debug_motor_ref_rf = motor_rf->motor_controller.pid_ref;
    chassis_debug_motor_ref_lb = motor_lb->motor_controller.pid_ref;
    chassis_debug_motor_ref_rb = motor_rb->motor_controller.pid_ref;
    chassis_debug_motor_speed_lf = motor_lf->measure.speed_aps;
    chassis_debug_motor_speed_rf = motor_rf->measure.speed_aps;
    chassis_debug_motor_speed_lb = motor_lb->measure.speed_aps;
    chassis_debug_motor_speed_rb = motor_rb->measure.speed_aps;
    chassis_debug_ff_lf = chassis_ff_lf;
    chassis_debug_ff_rf = chassis_ff_rf;
    chassis_debug_ff_lb = chassis_ff_lb;
    chassis_debug_ff_rb = chassis_ff_rb;
}

static float OutputShaftSpeedToMotorRef(float output_shaft_speed)
{
#if CHASSIS_USE_N630_VESC
    return output_shaft_speed * REDUCTION_RATIO_WHEEL * RAD_2_DEGREE;
#else
    return output_shaft_speed * REDUCTION_RATIO_WHEEL / RPM_2_RAD_PER_SEC;
#endif
}

static float MotorSpeedToOutputShaftSpeed(float motor_speed_deg_per_sec)
{
    return motor_speed_deg_per_sec * DEGREE_2_RAD / REDUCTION_RATIO_WHEEL;
}

void ChassisInit()
{
    Motor_Init_Config_s chassis_motor_config = {
        .can_init_config.can_handle = &hcan1,
        .controller_param_init_config = {
            .speed_PID = {
                .Kp = 5.0f,
                .Ki = 1.5f,
                .Kd = 0.0f,
                .IntegralLimit = 3000,
                .Improve = PID_Trapezoid_Intergral | PID_Integral_Limit | PID_Derivative_On_Measurement,
                .MaxOut = 15000,
                .Output_LPF_RC = 0.3f,
            },
        },
        .controller_setting_init_config = {
#if CHASSIS_USE_N630_VESC
            .angle_feedback_source = MOTOR_FEED,
            .speed_feedback_source = MOTOR_FEED,
            .outer_loop_type = SPEED_LOOP,
            .close_loop_type = SPEED_LOOP,
            .feedforward_flag = CURRENT_FEEDFORWARD, /* 力控底盘: 电流前馈(惯性/摩擦) */
#else
            .angle_feedback_source = MOTOR_FEED,
            .speed_feedback_source = MOTOR_FEED,
            .outer_loop_type = SPEED_LOOP,
            .close_loop_type = SPEED_LOOP,
            .feedforward_flag = CURRENT_FEEDFORWARD, /* 力控底盘: 电流前馈(惯性/摩擦) */
#endif
        },
#if CHASSIS_USE_N630_VESC
        .motor_type = N630,
#else
        .motor_type = M3508,
#endif
    };

    chassis_motor_config.can_init_config.tx_id = 1;
    chassis_motor_config.controller_setting_init_config.motor_reverse_flag = MOTOR_DIRECTION_NORMAL;
    chassis_motor_config.controller_param_init_config.current_feedforward_ptr = &chassis_ff_lf;

#if CHASSIS_USE_N630_VESC
    motor_lf = N630MotorInit(&chassis_motor_config);
#else
    motor_lf = PowerControlInit(&chassis_motor_config);

#endif

    chassis_motor_config.can_init_config.tx_id = 2;
    chassis_motor_config.controller_setting_init_config.motor_reverse_flag = MOTOR_DIRECTION_NORMAL;
    chassis_motor_config.controller_param_init_config.current_feedforward_ptr = &chassis_ff_rf;
#if CHASSIS_USE_N630_VESC
    motor_rf = N630MotorInit(&chassis_motor_config);
#else
    motor_rf = PowerControlInit(&chassis_motor_config);
#endif

    chassis_motor_config.can_init_config.tx_id = 3;
    chassis_motor_config.controller_setting_init_config.motor_reverse_flag = MOTOR_DIRECTION_NORMAL;
    chassis_motor_config.controller_param_init_config.current_feedforward_ptr = &chassis_ff_lb;
#if CHASSIS_USE_N630_VESC
    motor_lb = N630MotorInit(&chassis_motor_config);
#else
    motor_lb = PowerControlInit(&chassis_motor_config);
#endif

    chassis_motor_config.can_init_config.tx_id = 4;
    chassis_motor_config.controller_setting_init_config.motor_reverse_flag = MOTOR_DIRECTION_NORMAL;
    chassis_motor_config.controller_param_init_config.current_feedforward_ptr = &chassis_ff_rb;
#if CHASSIS_USE_N630_VESC
    motor_rb = N630MotorInit(&chassis_motor_config);
#else
    motor_rb = PowerControlInit(&chassis_motor_config);
#endif

    /* 力控底盘: 前馈模块初始化 (S 曲线设定值规划器; 惯性前馈开, 摩擦前馈待标定) */
    ChassisFeedforwardInit();
    ChassisSpinPlanInit();  /* [1228] 小陀螺自转 S 曲线规划器 (ChassisSpinPlan/SpinAcc 用) */

    referee_data = UITaskInit(&huart6, &ui_data);

    PID_Init_Config_s Buffer_pid_conf = {
        .Kp = 0.1f,
        .Ki = 0.0f,
        .Kd = 0.0f,
        .IntegralLimit = 1000,
        .Improve = PID_Trapezoid_Intergral | PID_Integral_Limit | PID_Derivative_On_Measurement,
        .MaxOut = 1000,
    };
    PIDInit(&buffer_PID, &Buffer_pid_conf);

    SuperCap_Init_Config_s cap_conf = {
        .can_config = {
            .can_handle = &hcan2,
            .tx_id = 0x302,
            .rx_id = 0x301,
        },
    };
    cap = SuperCapInit(&cap_conf);

#ifdef CHASSIS_BOARD
    Chassis_IMU_data = INS_Init();
    CANComm_Init_Config_s comm_conf = {
        .can_config = {
            .can_handle = &hcan1,
            .tx_id = 0x311,
            /* [1228] 0x312 → 0x100: 云台板发来的底盘控制指令 (两板同步改); 0x1xx 优先于 0x200 电机帧 */
            .rx_id = 0x100,
        },
        .recv_data_len = sizeof(Chassis_Ctrl_Cmd_s),
        .send_data_len = sizeof(Chassis_Upload_Data_s),
        /* [1228] 20×10ms = 200ms 没收到有效帧 → CANCommIsOnline=0 → ChassisTask 里做掉线停车保护 */
        .daemon_count = 20,
    };
    chasiss_can_comm = CANCommInit(&comm_conf);
#endif

#ifdef ONE_BOARD
    chassis_sub = SubRegister("chassis_cmd", sizeof(Chassis_Ctrl_Cmd_s));
    chassis_pub = PubRegister("chassis_feed", sizeof(Chassis_Upload_Data_s));
#endif
}

#define LF_CENTER ((HALF_TRACK_WIDTH + CENTER_GIMBAL_OFFSET_X + HALF_WHEEL_BASE - CENTER_GIMBAL_OFFSET_Y) * DEGREE_2_RAD)
#define RF_CENTER ((HALF_TRACK_WIDTH - CENTER_GIMBAL_OFFSET_X + HALF_WHEEL_BASE - CENTER_GIMBAL_OFFSET_Y) * DEGREE_2_RAD)
#define LB_CENTER ((HALF_TRACK_WIDTH + CENTER_GIMBAL_OFFSET_X + HALF_WHEEL_BASE + CENTER_GIMBAL_OFFSET_Y) * DEGREE_2_RAD)
#define RB_CENTER ((HALF_TRACK_WIDTH - CENTER_GIMBAL_OFFSET_X + HALF_WHEEL_BASE + CENTER_GIMBAL_OFFSET_Y) * DEGREE_2_RAD)

static void MecanumCalculate()
{
    vt_lf = (-chassis_vx - chassis_vy - chassis_cmd_recv.wz * LF_CENTER) / RADIUS_WHEEL;
    vt_rf = (-chassis_vx + chassis_vy - chassis_cmd_recv.wz * RF_CENTER) / RADIUS_WHEEL;
    vt_lb = (chassis_vx - chassis_vy - chassis_cmd_recv.wz * LB_CENTER) / RADIUS_WHEEL;
    vt_rb = (chassis_vx + chassis_vy - chassis_cmd_recv.wz * RB_CENTER) / RADIUS_WHEEL;
}


/* ==== 偏心小陀螺: 旋转中心 = yaw 轴 (相对底盘几何中心偏后 130mm) ====
 * 原来 wz 项四轮统一用 WHEEL_DIST_TO_CENTER(180) → 模型是绕底盘中心转.
 * 偏心: 每轮 k_i = 180 + Δ_i,  Δ_i = cy·u_ix − cx·u_iy
 *   (cx, cy) = yaw 轴相对底盘几何中心的位置 (mm, x 前正 / y 左正)
 *   u_i = 各轮线性项的方向 (-g 的符号约定): LF(-s,-s) RF(+s,-s) LB(-s,+s) RB(+s,+s), s=√2/2
 * 实测: 先取 cx=-130 时旋转中心跑到了"中心前 130" (反了) → 取反 cx=+130 (等效前后对调):
 *      前轮 LF/RF = 180+91.9 = 271.9 ; 后轮 LB/RB = 180-91.9 = 88.1 → 旋转中心在中心后 130 = yaw 轴 */
#define YAW_OFFSET_X (130.0f) /* mm: 公式用 +130 才让中心落在 -130(yaw 轴, 偏后) — 实测对号 */
#define YAW_OFFSET_Y (0.0f)    /* mm, 左正 */
#define HALF_SQRT2 0.70710678f
#define OMNI_K_LF (WHEEL_DIST_TO_CENTER + HALF_SQRT2 * (YAW_OFFSET_X - YAW_OFFSET_Y))
#define OMNI_K_RF (WHEEL_DIST_TO_CENTER + HALF_SQRT2 * (YAW_OFFSET_X + YAW_OFFSET_Y))
#define OMNI_K_LB (WHEEL_DIST_TO_CENTER - HALF_SQRT2 * (YAW_OFFSET_X + YAW_OFFSET_Y))
#define OMNI_K_RB (WHEEL_DIST_TO_CENTER + HALF_SQRT2 * (YAW_OFFSET_Y - YAW_OFFSET_X))

/* ==== 四轮配平 (2026-12-26 第2版: "前后配平") ====
 * 12-26 ember/wasd 按“实际转向”复核: 残余随运动方向变 (方向相关的, 不是固定左右差)
 *   C = 四轮“同向”残差 (C<0 左旋 / C>0 右旋), C ≈ wz(°/s) / 19
 *   前进: C≈−0.02 (左旋, 只偏 1~2° 就停)      后退: C≈+0.095 (右旋, 累积到 8~9°)
 *   左移: C≈−0.11 (左旋)                       右移: C≈+0.12 (右旋)
 * 对 13 段做最小二乘: C ≈ −1.27%·a − 3.81%·b
 *   · 左右项 a: 左略快 ~1.3% → 前进左旋 / 后退右旋
 *   · 前后项 b: 前快后慢 ~3.8% → 左移左旋 / 右移右旋
 *     实测左移/右移时前轮|ω|比后轮大 ~7.5% (例: 左移 前 3.41 vs 后 3.14)
 *     ← “重心偏后”→ 后轮负载大 → 横向滚子阻力大 → 后轮慢 ✓
 *   · 前进时 b≈0, 只剩小的左右项 → 1~2°; 后退时叠加 → 一路累积
 * 修法: 旧的 左右 1.015/0.985 改成 前/后 配平 (左右拉平):
 *   LF 0.964  RF 0.960  LB 1.040  RB 1.036   (旧值 ×(1−g), g: LF+5.1% RF+2.5% LB−2.5% RB−5.1%)
 * ⚠ 只影响 vt (速度环给定), 不动 wz 的偏心 K 项。
 *
 * --- 第3版 (12-26 20:45 lr/fb 实测, 当时直行纠偏因 guard bug 是死的) ---
 *   新 trim(0.96/1.04) 过头: 左移 C −0.11→+0.19(翻号), 右移 +0.12→−0.13, 前进 −0.02→+0.036
 *   拟合: 旧 trim δ_LR=+1.27% δ_FR=+3.81%  →  新 trim δ_LR=+0.07% δ_FR=−4.86%
 *   → 左右已到位(保留), 前后过头(回退一半): 对数线性插值得
 *     LF 0.984  RF 0.981  LB 1.017  RB 1.015   (LR≈1.003, FR≈0.967)
 *   ⚠ 注意 trim 对 "前后" 的灵敏度 ~1.1, 对 "左右" 只有 ~0.46 → 别按同一个比例调 */
#define OMNI_TRIM_LF 0.984f
#define OMNI_TRIM_LB 1.017f
#define OMNI_TRIM_RF 0.981f
#define OMNI_TRIM_RB 1.015f

static void OmniCalculate()
{
    vt_lf = (-sqrt(2.0f) / 2.0f * chassis_vx - sqrt(2.0f) / 2.0f * chassis_vy + chassis_cmd_recv.wz * DEGREE_2_RAD * OMNI_K_LF) / RADIUS_WHEEL;
    vt_rf = (sqrt(2.0f) / 2.0f * chassis_vx - sqrt(2.0f) / 2.0f * chassis_vy + chassis_cmd_recv.wz * DEGREE_2_RAD * OMNI_K_RF) / RADIUS_WHEEL;
    vt_lb = (-sqrt(2.0f) / 2.0f * chassis_vx + sqrt(2.0f) / 2.0f * chassis_vy + chassis_cmd_recv.wz * DEGREE_2_RAD * OMNI_K_LB) / RADIUS_WHEEL;
    vt_rb = (sqrt(2.0f) / 2.0f * chassis_vx + sqrt(2.0f) / 2.0f * chassis_vy + chassis_cmd_recv.wz * DEGREE_2_RAD * OMNI_K_RB) / RADIUS_WHEEL;

    /* 四轮配平: 左轮慢→目标抬高, 右轮快→目标压低 */
    vt_lf *= OMNI_TRIM_LF;
    vt_rf *= OMNI_TRIM_RF;
    vt_lb *= OMNI_TRIM_LB;
    vt_rb *= OMNI_TRIM_RB;
}


static void LimitChassisOutput()
{
#if CHASSIS_USE_N630_VESC
    N630MotorSetRef(motor_lf, OutputShaftSpeedToMotorRef(vt_lf));
    N630MotorSetRef(motor_rf, OutputShaftSpeedToMotorRef(vt_rf));
    N630MotorSetRef(motor_lb, OutputShaftSpeedToMotorRef(vt_lb));
    N630MotorSetRef(motor_rb, OutputShaftSpeedToMotorRef(vt_rb));
#else
    DJIMotorSetRef(motor_lf, OutputShaftSpeedToMotorRef(vt_lf));
    DJIMotorSetRef(motor_rf, OutputShaftSpeedToMotorRef(vt_rf));
    DJIMotorSetRef(motor_lb, OutputShaftSpeedToMotorRef(vt_lb));
    DJIMotorSetRef(motor_rb, OutputShaftSpeedToMotorRef(vt_rb));
#endif
}

static void EstimateSpeed()
{
}

void ChassisTask()
{
#ifdef ONE_BOARD
    SubGetMessage(chassis_sub, &chassis_cmd_recv);
#endif
#ifdef CHASSIS_BOARD
    chassis_cmd_recv = *(Chassis_Ctrl_Cmd_s *)CANCommGet(chasiss_can_comm);

    /* [1228] 底盘控制指令掉线保护: 云台板 0x100(原 0x312) 超过 200ms 没收到有效帧 → 用零指令停车,
     * 不再拿最后一帧旧指令继续跑 (CANCommGet 永远返回最后一份好数据 → "踩杆没反应、车还在开").
     * 看 dbg_chassis_cmd_online: =0 就是板间控制帧丢了; dbg_chassis_cmd_lost_cnt 累计丢的次数. */
    dbg_chassis_cmd_online = CANCommIsOnline(chasiss_can_comm) ? 1u : 0u;
    if (!dbg_chassis_cmd_online)
    {
        chassis_cmd_recv.vx = 0.0f;
        chassis_cmd_recv.vy = 0.0f;
        chassis_cmd_recv.wz = 0.0f;
        chassis_cmd_recv.chassis_rotate_wz = 0.0f;
        dbg_chassis_cmd_lost_cnt++;
    }
#endif

    chassis_debug_recv_vx = chassis_cmd_recv.vx;
    chassis_debug_recv_vy = chassis_cmd_recv.vy;
    chassis_debug_recv_offset_angle = chassis_cmd_recv.offset_angle;
    chassis_debug_recv_wz = chassis_cmd_recv.wz;

    SetPowerLimit(1000000.0f);
    //SetPowerLimit(referee_data->GameRobotState.chassis_power_limit);

    if (chassis_cmd_recv.chassis_mode == CHASSIS_ZERO_FORCE)
    {

#if CHASSIS_USE_N630_VESC
        N630MotorEnable(motor_lf);
        N630MotorEnable(motor_rf);
        N630MotorEnable(motor_lb);
        N630MotorEnable(motor_rb);
#else
        DJIMotorEnable(motor_lf);
        DJIMotorEnable(motor_rf);
        DJIMotorEnable(motor_lb);
        DJIMotorEnable(motor_rb);
#endif
    }

    switch (chassis_cmd_recv.chassis_mode)
    {
    case CHASSIS_NO_FOLLOW:
        chassis_cmd_recv.wz = 0;
        break;
    case CHASSIS_FOLLOW_GIMBAL_YAW:
        chassis_cmd_recv.wz = -1.5f * chassis_cmd_recv.offset_angle * abs(chassis_cmd_recv.offset_angle);
        break;
    case CHASSIS_ROTATE:
        chassis_cmd_recv.wz = chassis_cmd_recv.chassis_rotate_wz; // 小陀螺转速由云台板经 0x312 下发 (VR6)
        break;
    default:
        break;
    }

    /* [1228] 小陀螺力控: 对 wz 目标做二阶规划 (S 曲线: VMAX 600, AMAX 400°/s², JERK 2000°/s³)
     * → 起停柔和; 规划后的角加速度给下面的 ChassisForceResolve 做转动惯量前馈。
     * (与 Omni-main 的接法一致: 所有模式的 wz 都过 SpinPlan) */
    chassis_debug_rotate_wz = chassis_cmd_recv.chassis_rotate_wz; /* VR6 原始目标 (规划前) */
    chassis_cmd_recv.wz = ChassisSpinPlan(chassis_cmd_recv.wz);
    chassis_debug_spin_acc = ChassisSpinAcc();

    // 底盘速度指令由非零跳变到零时, 边沿清零四轮速度环积分, 消除停车积分拖尾
    static uint8_t chassis_cmd_zero_last = 0;
    uint8_t chassis_cmd_zero_now = (chassis_cmd_recv.vx > -0.5f && chassis_cmd_recv.vx < 0.5f) &&
                                   (chassis_cmd_recv.vy > -0.5f && chassis_cmd_recv.vy < 0.5f) &&
                                   (chassis_cmd_recv.wz > -0.5f && chassis_cmd_recv.wz < 0.5f);
    if (chassis_cmd_zero_last && !chassis_cmd_zero_now)
    {
        motor_lf->motor_controller.speed_PID.Iout  = 0.0f;
        motor_lf->motor_controller.speed_PID.ITerm = 0.0f;
        motor_rf->motor_controller.speed_PID.Iout  = 0.0f;
        motor_rf->motor_controller.speed_PID.ITerm = 0.0f;
        motor_lb->motor_controller.speed_PID.Iout  = 0.0f;
        motor_lb->motor_controller.speed_PID.ITerm = 0.0f;
        motor_rb->motor_controller.speed_PID.Iout  = 0.0f;
        motor_rb->motor_controller.speed_PID.ITerm = 0.0f;
    }
    chassis_cmd_zero_last = chassis_cmd_zero_now;

    /* ==== 直行纠偏 v2 (2026-12-26): 航向保持(P) + 阻尼(D), 基准 = 起步时的 offset ==== */
    {
        static float yaw_off_prev = 0.0f;
        static float yaw_t_prev = 0.0f;
        static float yaw_rate_f = 0.0f;
        static float yaw_off_ref = 0.0f;
        static uint8_t yaw_corr_init = 0;
        static uint8_t yaw_moving_last = 0;

        float yaw_now = DWT_GetTimeline_ms();
        float yaw_dt = (yaw_now - yaw_t_prev) * 0.001f;
        float yaw_off = chassis_cmd_recv.offset_angle;
        float corr = 0.0f;
        float e = 0.0f;

        if (yaw_corr_init && yaw_dt > 0.0005f && yaw_dt < 0.05f)
        {
            float d_off = yaw_off - yaw_off_prev;
            /* offset 只有 1° 分辨率(200Hz): 正常跳 1° 的瞬时速率就是 200°/s → 只能按单拍跳变量判脏数据 */
            if (fabsf(d_off) <= YAW_CORR_DOFF_MAX)
            {
                float rate_raw = d_off / yaw_dt;
                yaw_rate_f += (rate_raw - yaw_rate_f) * (yaw_dt / (YAW_CORR_TAU + yaw_dt));
            }

            float vmag = fabsf(chassis_cmd_recv.vx) + fabsf(chassis_cmd_recv.vy);
            uint8_t moving = (chassis_cmd_recv.chassis_mode == CHASSIS_NO_FOLLOW &&
                              vmag > YAW_CORR_V_MIN);
            if (moving)
            {
                if (!yaw_moving_last)   /* 刚起步: 当前 offset = 期望航向 */
                    yaw_off_ref = yaw_off;

                e = yaw_off - yaw_off_ref;
                if (fabsf(e) > YAW_HOLD_E_MAX || fabsf(yaw_rate_f) >= YAW_CORR_RATE_MAX)
                {
                    /* 偏太多 / 正在快速转云台 → 认为是你有意转, 基准对齐当前 offset */
                    yaw_off_ref = yaw_off;
                    e = 0.0f;
                }
                corr = YAW_CORR_SIGN * (YAW_HOLD_KP * e + YAW_HOLD_KD * yaw_rate_f);
                LIMIT_MIN_MAX(corr, -YAW_CORR_MAX, YAW_CORR_MAX);
                chassis_cmd_recv.wz += corr;
            }
            else
            {
                yaw_rate_f = 0.0f;   /* 停车/换档: 清零; 下次起步重新取基准 */
            }
            yaw_moving_last = moving;
        }
        yaw_corr_init = 1;
        yaw_off_prev = yaw_off;
        yaw_t_prev = yaw_now;
        chassis_debug_yaw_rate = yaw_rate_f;
        chassis_debug_yaw_corr = corr;
        chassis_debug_yaw_err = e;
    }

    static float sin_theta, cos_theta;
    cos_theta = arm_cos_f32(chassis_cmd_recv.offset_angle * DEGREE_2_RAD);
    sin_theta = arm_sin_f32(chassis_cmd_recv.offset_angle * DEGREE_2_RAD);
    chassis_vx = chassis_cmd_recv.vx * cos_theta + chassis_cmd_recv.vy * sin_theta;
    chassis_vy = -chassis_cmd_recv.vx * sin_theta + chassis_cmd_recv.vy * cos_theta;
   

#if CHASSIS_TYPE
    MecanumCalculate();
#else
    OmniCalculate();
#endif

    /* 力控底盘: 四轮期望/实测轮速 → 前馈模块 (算出 chassis_ff_* 电流前馈)
     * 期望轮速用规划后的 vt_ff (CHASSIS_FF_USE_PLANNED_REF=1 时回写) */
    {
        float vt_ff[4] = {vt_lf, vt_rf, vt_lb, vt_rb};
        float v_meas_ff[4] = {
            MotorSpeedToOutputShaftSpeed(motor_lf->measure.speed_aps),
            MotorSpeedToOutputShaftSpeed(motor_rf->measure.speed_aps),
            MotorSpeedToOutputShaftSpeed(motor_lb->measure.speed_aps),
            MotorSpeedToOutputShaftSpeed(motor_rb->measure.speed_aps),
        };
        ChassisFeedforward(vt_ff, v_meas_ff);
#if CHASSIS_FF_USE_PLANNED_REF
        vt_lf = vt_ff[0];
        vt_rf = vt_ff[1];
        vt_lb = vt_ff[2];
        vt_rb = vt_ff[3];
#endif
    }

    /* [1228] 小陀螺转动惯量前馈: Mz = J·α_z (α 来自 SpinPlan) → ForceResolve 分配到 4 轮电流,
     * 叠到 chassis_ff_* (即电机 current_feedforward_ptr 指向的变量) 上。
     * ax/ay 传 0: 平动惯性已由轮级 GAIN·a_ref 前馈覆盖; 这里只管自转那一项。
     * ⚠ J 用 CHASSIS_ROT_INERTIA (0.45 占位, 待辨识); 与 Omni-main 的接法一致。 */
    {
        float wheel_current_ff[4];
        ChassisForceResolve(0.0f, 0.0f, ChassisSpinAcc() * DEGREE_2_RAD, wheel_current_ff);
        chassis_ff_lf += wheel_current_ff[0];
        chassis_ff_rf += wheel_current_ff[1];
        chassis_ff_lb += wheel_current_ff[2];
        chassis_ff_rb += wheel_current_ff[3];
        chassis_debug_spin_ff_lf = wheel_current_ff[0];
        chassis_debug_spin_ff_rf = wheel_current_ff[1];
        chassis_debug_spin_ff_lb = wheel_current_ff[2];
        chassis_debug_spin_ff_rb = wheel_current_ff[3];
    }

    target_lf = vt_lf;
    now_lf = MotorSpeedToOutputShaftSpeed(motor_lf->measure.speed_aps);
    LimitChassisOutput();
    UpdateChassisDebugData();
    EstimateSpeed();
    output_lf = motor_lf->motor_controller.speed_PID.Output;

#ifdef ONE_BOARD
    PubPushMessage(chassis_pub, (void *)&chassis_feedback_data);
#endif
#ifdef CHASSIS_BOARD
    /* [1228] 0x311 底盘反馈(rest_heat 等, 2 分片) 200Hz→100Hz: 给 CAN1 省 200 帧/s */
    {
        static uint8_t up_tx_div;
        if (++up_tx_div >= 2)
        {
            up_tx_div = 0;
            CANCommSend(chasiss_can_comm, (void *)&chassis_feedback_data);
        }
    }
#endif
}
