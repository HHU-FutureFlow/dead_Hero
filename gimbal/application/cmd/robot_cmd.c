// app
#include "robot_def.h"

// Temporary yaw step test. Set to 0 to remove this test behavior.
#define YAW_STEP_TEST_ENABLE 0 // 改动清单B: 关闭云台 yaw 扫描测试(自走), 恢复视觉正常交回控制权
#define YAW_STEP_TEST_ANGLE 90.0f

#if YAW_STEP_TEST_ENABLE
volatile float yaw_test_key_rise;
volatile float yaw_test_target;
static uint8_t yaw_test_last_key_count;
#endif

#include "robot_cmd.h"
// module
#include "remote_control.h"
#include "ins_task.h"
#include "master_process.h"
#include "sp_protocol.h"
#include "message_center.h"
#include "general_def.h"
#include "dji_motor.h"
#include "bmi088.h"
#include "shoot.h" // ShootLatencyKick(): 单发延迟测量
// bsp
#include "bsp_dwt.h"
#include "bsp_log.h"
// module(遥控转发帧组帧用)
#include "crc8.h"
#include <string.h>
#include <stdlib.h>

// 裁判系统真实弹速反馈(m/s), 定义于 referee_task.c, 取值自裁判 0x0207 ShootData.bullet_speed
extern volatile float dbg_bullet_speed;

// VarScope 观测变量: 视觉SP下发 yaw 命令(deg)
volatile float dbg_vision_yaw_cmd = 0.0f;
// VarScope 观测变量: 视觉SP mode(-1离线/NULL, 0待机, 1/2有效跟踪) / 原始yaw(rad)
volatile float dbg_vision_mode = -1.0f;
volatile float dbg_vision_yaw_raw = 0.0f;
// VarScope 观测变量: 视觉SP下发 pitch 原始值(rad) / 按 VISION_PITCH_SIGN 变换后转deg的命令(deg)
volatile float dbg_vision_pitch = 0.0f;
volatile float dbg_vision_pitch_cmd = 0.0f;
// VarScope 帧龄观测: 距上一帧有效视觉SP帧的毫秒数(正常在线 <=25ms, 持续增长=断链/卡帧)
extern volatile uint32_t sp_rx_tick_ms;
extern uint32_t HAL_GetTick(void);
volatile float dbg_vision_frame_age_ms = 0.0f;
// VarScope 实测接收频率桥接: 上位机→云台 SP 帧的实际到达频率 / 帧间隔 / 最坏间隔
//  sp_rx_freq_hz     1s 窗口平均频率(Hz), 直接读这个就是"实际下发频率"
//  sp_rx_dt_ms       相邻有效帧间隔(ms), 抖动/粘帧观察
//  sp_rx_dt_max_ms   窗口内最大帧间隔(ms), 最坏丢帧观察
extern volatile float sp_rx_freq_hz;
extern volatile float sp_rx_dt_ms;
extern volatile float sp_rx_dt_max_ms;
extern volatile uint32_t sp_rx_frame_cnt;
volatile float dbg_vision_rx_freq_hz = 0.0f;
volatile float dbg_vision_rx_dt_ms = 0.0f;
volatile float dbg_vision_rx_dt_max_ms = 0.0f;
volatile uint32_t dbg_vision_rx_frame_cnt = 0;
// VarScope 观测变量: 视觉SP下发 yaw 速度前馈(deg/s, 已按 VISION_YAW_SIGN 取反) / 加速度前馈(rad/s^2, 已取反)
volatile float dbg_vision_yaw_vel = 0.0f;
volatile float dbg_vision_yaw_acc = 0.0f;
// VarScope 观测变量: 视觉SP下发 pitch 速度前馈(rad/s, 已按 VISION_PITCH_SIGN 变换, 当前 sign=+1)/ 加速度前馈(rad/s^2, 同)
//   单位保持 rad 域(与云台速度环反馈 IMU Gyro 同域), 与 yaw 的 deg/s 不同, 不做 rad->deg 转换
volatile float dbg_vision_pitch_vel = 0.0f;
volatile float dbg_vision_pitch_acc = 0.0f;

// VarScope 观测变量: 遥控器摇杆/拨轮原始值(桥接 rc_data[TEMP].rc.*, 用于验证中位残留)
volatile float dbg_rc_rocker_l_ = 0.0f; // 左水平
volatile float dbg_rc_rocker_l1 = 0.0f; // 左竖直
volatile float dbg_rc_rocker_r_ = 0.0f; // 右水平
volatile float dbg_rc_rocker_r1 = 0.0f; // 右竖直
volatile float dbg_rc_dial      = 0.0f; // 拨轮
volatile float dbg_rc_vr6       = 0.0f; // CH6 旋钮 (VR6, 小陀螺)

// 私有宏,自动将编码器转换成角度值
#define YAW_ALIGN_ANGLE (23.0f) /* 云台正对车头时的编码器单圈角(度): 实测 yaw_single_round_deg=23 (2026-12-21) */
#define PTICH_HORIZON_ANGLE (PITCH_HORIZON_ECD * ECD_ANGLE_COEF_DJI) // pitch水平时电机的角度,0-360

static float LimitPitchTarget(float pitch_target)//pitch角度上下限
{
    if (pitch_target > 15.0f)
        return 15.0f;
    if (pitch_target < -28.0f)
        return -28.0f;
    return pitch_target;
}

/* cmd应用包含的模块实例指针和交互信息存储*/
#ifdef GIMBAL_BOARD // 对双板的兼容,条件编译
#include "can_comm.h"
static CANCommInstance *cmd_can_comm; // 双板通信
static CANInstance *rc_can_tx;        // 遥控原始值转发(CAN 0x352, 云台→底盘, 仅发送)
static RC_Trans_Data_s rc_trans_send; // 转发帧打包缓冲区
#endif
#ifdef ONE_BOARD
static Publisher_t *chassis_cmd_pub;   // 底盘控制消息发布者
static Subscriber_t *chassis_feed_sub; // 底盘反馈信息订阅者
#endif                                 // ONE_BOARD

static Chassis_Ctrl_Cmd_s chassis_cmd_send;      // 发送给底盘应用的信息,包括控制信息和UI绘制相关
static Chassis_Upload_Data_s chassis_fetch_data; // 从底盘应用接收的反馈信息信息,底盘功率枪口热量与底盘运动状态等

static RC_ctrl_t *rc_data;              // 遥控器数据,初始化时返回

static Publisher_t *gimbal_cmd_pub;            // 云台控制消息发布者
static Subscriber_t *gimbal_feed_sub;          // 云台反馈信息订阅者
static Gimbal_Ctrl_Cmd_s gimbal_cmd_send;      // 传递给云台的控制信息
static Gimbal_Upload_Data_s gimbal_fetch_data; // 从云台获取的反馈信息

static Publisher_t *shoot_cmd_pub;           // 发射控制消息发布者
static Subscriber_t *shoot_feed_sub;         // 发射反馈信息订阅者
static Shoot_Ctrl_Cmd_s shoot_cmd_send;      // 传递给发射的控制信息
static Shoot_Upload_Data_s shoot_fetch_data; // 从发射获取的反馈信息

static Robot_Status_e robot_state; // 机器人整体工作状态

BMI088Instance *bmi088_test; // 云台IMU
BMI088_Data_t bmi088_data;
static uint8_t keyboard_shoot_allowed;
static uint8_t keyboard_shoot_last_key_count;
volatile uint8_t keyboard_shoot_fire_active;
#if YAW_STEP_TEST_ENABLE
static void YawStepTestSet(uint8_t keyboard_mode)
{
    uint8_t key_count = rc_data[TEMP].key_count[KEY_PRESS][Key_X];

    yaw_test_key_rise = 0.0f;
    if (keyboard_mode && key_count != yaw_test_last_key_count)
    {
        gimbal_cmd_send.yaw += YAW_STEP_TEST_ANGLE;
        yaw_test_key_rise = 1.0f;
    }

    yaw_test_last_key_count = key_count;
    yaw_test_target = gimbal_cmd_send.yaw;
}
#endif

void RobotCMDInit()
{
    // BMI088_Init_Config_s bmi088_config = {
    //     .cali_mode = BMI088_CALIBRATE_ONLINE_MODE,
    //     .work_mode = BMI088_BLOCK_TRIGGER_MODE,
    //     .spi_acc_config = {
    //         .spi_handle = &hspi1,
    //         .GPIOx = GPIOA,
    //         .cs_pin = GPIO_PIN_4,
    //         .spi_work_mode = SPI_DMA_MODE,
    //     },
    //     .acc_int_config = {
    //         .GPIOx = GPIOC,
    //         .GPIO_Pin = GPIO_PIN_4,
    //         .exti_mode = GPIO_EXTI_MODE_RISING,
    //     },
    //     .spi_gyro_config = {
    //         .spi_handle = &hspi1,
    //         .GPIOx = GPIOB,
    //         .cs_pin = GPIO_PIN_0,
    //         .spi_work_mode = SPI_DMA_MODE,
    //     },
    //     .gyro_int_config = {
    //         .GPIO_Pin = GPIO_PIN_5,
    //         .GPIOx = GPIOC,
    //         .exti_mode = GPIO_EXTI_MODE_RISING,
    //     },
    //     .heat_pwm_config = {
    //         .htim = &htim10,
    //         .channel = TIM_CHANNEL_1,
    //         .period = 1,
    //     },
    //     .heat_pid_config = {
    //         .Kp = 0.5,
    //         .Ki = 0,
    //         .Kd = 0,
    //         .DeadBand = 0.1,
    //         .Improve = PID_Trapezoid_Intergral | PID_Integral_Limit | PID_Derivative_On_Measurement,
    //         .IntegralLimit = 100,
    //         .MaxOut = 100,
    //     },
    // };
    //bmi088_test = BMI088Register(&bmi088_config);
   rc_data = RemoteControlInit(&huart3);   // 修改为对应串口,注意如果是自研板dbus协议串口需选用添加了反相器的那个
    // vision_recv_data = VisionInit(&huart1); // 已停用(改动清单C): 旧VCP协议停用, USB由SP协议(sp_protocol)独占; vision_recv_data保持NULL仅供旧分支兼容

    gimbal_cmd_pub = PubRegister("gimbal_cmd", sizeof(Gimbal_Ctrl_Cmd_s));
    gimbal_feed_sub = SubRegister("gimbal_feed", sizeof(Gimbal_Upload_Data_s));
    shoot_cmd_pub = PubRegister("shoot_cmd", sizeof(Shoot_Ctrl_Cmd_s));
    shoot_feed_sub = SubRegister("shoot_feed", sizeof(Shoot_Upload_Data_s));

#ifdef ONE_BOARD // 双板兼容
    chassis_cmd_pub = PubRegister("chassis_cmd", sizeof(Chassis_Ctrl_Cmd_s));
    chassis_feed_sub = SubRegister("chassis_feed", sizeof(Chassis_Upload_Data_s));
#endif // ONE_BOARD
#ifdef GIMBAL_BOARD
    CANComm_Init_Config_s comm_conf = {
        .can_config = {
            .can_handle = &hcan1,
            .tx_id = 0x312,
            .rx_id = 0x311,
        },
        .recv_data_len = sizeof(Chassis_Upload_Data_s),
        .send_data_len = sizeof(Chassis_Ctrl_Cmd_s),
    };
    cmd_can_comm = CANCommInit(&comm_conf);

    // 遥控原始值转发 CAN 实例: 云台板仅发送(0x352), 无人回发该 ID, rx 占位避免过滤器冲突
    CAN_Init_Config_s rc_tx_config = {
        .can_handle = &hcan1,
        .tx_id = 0x352,
        .rx_id = 0x352,
    };
    rc_can_tx = CANRegister(&rc_tx_config);
#endif // GIMBAL_BOARD
    gimbal_cmd_send.pitch = -8.0f; /* 上电锁 -8°(IMU Pitch 角度) */

    robot_state = ROBOT_READY; // 启动时机器人进入工作模式,后续加入所有应用初始化完成之后再进入
}

/**
 * @brief 根据gimbal app传回的当前电机角度计算和零位的误差
 *        单圈绝对角度的范围是0~360,说明文档中有图示
 *
 */
static void CalcOffsetAngle()
{
    /* 云台相对底盘转角 = 编码器单圈角(0~360°) - 云台正对车头时的编码器角, 归一化到 (-180, 180] */
    float angle = gimbal_fetch_data.yaw_motor_single_round_angle;
    float offset = angle - YAW_ALIGN_ANGLE;
    if (offset > 180.0f)
        offset -= 360.0f;
    else if (offset < -180.0f)
        offset += 360.0f;
    chassis_cmd_send.offset_angle = offset;
}

/**
 * @brief 控制输入为遥控器(调试时)的模式和控制量设置
 *
 */
#if REMOTE_CONTROL_USE_SBUS
#define CHASSIS_RC_MAX_SPEED 500.0f /* 满杆底盘速度 mm/s */
static const struct
{
    float yaw_direction, pitch_direction;
    float yaw_rate, pitch_rate; // 满杆角速度，度/秒
    int deadband;
} sbus_gimbal_config = {-1.0f, -1.0f, 60.0f, 60.0f, 20}; /* yaw_direction, pitch_direction 都取反: 摇杆上下/左右都反了 */

static float SbusGimbalAxis(int value)
{
    int deadband = sbus_gimbal_config.deadband;
    if (value > deadband)
        return (float)(value - deadband) / (660 - deadband);
    if (value < -deadband)
        return (float)(value + deadband) / (660 - deadband);
    return 0;
}

static void SbusGimbalControl(void)
{
    static float last_ms;
    float now = DWT_GetTimeline_ms();
    float dt = last_ms ? (now - last_ms) * 0.001f : 0;
    last_ms = now;
    if (dt < 0 || dt > 0.03f)
        dt = 0;
    if (switch_is_down(rc_data[TEMP].rc.switch_right))
        return;
    gimbal_cmd_send.yaw += sbus_gimbal_config.yaw_direction *
        SbusGimbalAxis(rc_data[TEMP].rc.rocker_r_) * sbus_gimbal_config.yaw_rate * dt;
    gimbal_cmd_send.pitch += sbus_gimbal_config.pitch_direction *
        SbusGimbalAxis(rc_data[TEMP].rc.rocker_r1) * sbus_gimbal_config.pitch_rate * dt;
}
#endif

static void RemoteControlSet()
{
    shoot_cmd_send.shoot_mode = SHOOT_ON;
    // 控制底盘和云台运行模式
    if (switch_is_down(rc_data[TEMP].rc.switch_right)) // CH8 下档 = 失能
    {
        chassis_cmd_send.chassis_mode = CHASSIS_ZERO_FORCE;
        gimbal_cmd_send.gimbal_mode = GIMBAL_ZERO_FORCE;
    }
    else // CH8 上档 = 使能
    {
        chassis_cmd_send.chassis_mode = CHASSIS_NO_FOLLOW;
        gimbal_cmd_send.gimbal_mode = GIMBAL_GYRO_MODE;
    }

    // 云台参数 (SBUS: 右摇杆 CH1/CH2 控 yaw/pitch)
    SbusGimbalControl();

    // 底盘参数 (SBUS: 左摇杆 CH3/CH4 控 vx/vy)
    chassis_cmd_send.vx = SbusGimbalAxis(rc_data[TEMP].rc.rocker_l1) * CHASSIS_RC_MAX_SPEED; // 前后
    chassis_cmd_send.vy = SbusGimbalAxis(rc_data[TEMP].rc.rocker_l_) * CHASSIS_RC_MAX_SPEED;  // 左右

    // 遥控器模式固定 30m/s 档: 摩擦轮目标 40000
    shoot_cmd_send.bullet_speed = SMALL_AMU_30;
    // 摩擦轮控制,拨轮向上打为负,向下为正
    if (rc_data[TEMP].rc.dial < -100) // 向上超过100,打开摩擦轮
        shoot_cmd_send.friction_mode = FRICTION_ON;
    else
        shoot_cmd_send.friction_mode = FRICTION_OFF;
    // 拨弹控制: 单发(边沿触发, 参考原工程 ShootRemoteSet)
    // 拨轮越过 -500 的上升沿触发一次 LOAD_1_BULLET, 保持 700ms 后自动回 LOAD_STOP;
    // 只有拨轮回中(> -500)后再推过 -500 才触发下一发, 按住不放不连发。
    {
        float now_ms = DWT_GetTimeline_ms();
        static uint8_t dial_trigger_last = 0;
        static float single_shot_end_ms = 0.0f;
        uint8_t trig = (rc_data[TEMP].rc.dial < -500) ? 1u : 0u;
        if (trig && !dial_trigger_last)
        {
            single_shot_end_ms = now_ms + 700.0f; // SHOOT_SINGLE_HOLD_MS
            ShootLatencyKick();                   /* 单发指令发出, 开始测延迟(dbg_lat_ms) */
        }
        dial_trigger_last = trig;
        shoot_cmd_send.load_mode = (now_ms < single_shot_end_ms) ? LOAD_1_BULLET : LOAD_STOP;
    }
    // 射频控制,固定每秒1发,后续可以根据左侧拨轮的值大小切换射频,
    shoot_cmd_send.shoot_rate = 16;

    // VarScope 桥接: 摇杆/拨轮原始值(中位残留验证), rc_data 由 RemoteControlInit 赋值, 进入本函数前已判空
    dbg_rc_rocker_l_ = (float)rc_data[TEMP].rc.rocker_l_;
    dbg_rc_rocker_l1 = (float)rc_data[TEMP].rc.rocker_l1;
    dbg_rc_rocker_r_ = (float)rc_data[TEMP].rc.rocker_r_;
    dbg_rc_rocker_r1 = (float)rc_data[TEMP].rc.rocker_r1;
    dbg_rc_dial      = (float)rc_data[TEMP].rc.dial;
}

/**
 * @brief 输入为键鼠时模式和控制量设置
 *
 */
static void MouseKeySet()
{
    uint8_t key_count;
    float keyboard_speed;

    if (switch_is_down(rc_data[TEMP].rc.switch_right)) // CH8 下档 = 失能
    {
        chassis_cmd_send.chassis_mode = CHASSIS_ZERO_FORCE;
        gimbal_cmd_send.gimbal_mode = GIMBAL_ZERO_FORCE;
    }
    else // CH8 上档 = 使能
    {
        chassis_cmd_send.chassis_mode = CHASSIS_NO_FOLLOW;
        gimbal_cmd_send.gimbal_mode = GIMBAL_GYRO_MODE;
    }
    gimbal_cmd_send.yaw += (float)rc_data[TEMP].mouse.x / 660 * 10; // 系数待测
    gimbal_cmd_send.pitch += (float)rc_data[TEMP].mouse.y / 660 * 10;

    switch (rc_data[TEMP].key_count[KEY_PRESS][Key_Z] % 3) // Z键设置弹速
    {
    case 0:
        shoot_cmd_send.bullet_speed = 15;
        break;
    case 1:
        shoot_cmd_send.bullet_speed = 18;
        break;
    default:
        shoot_cmd_send.bullet_speed = 30;
        break;
    }
    switch (rc_data[TEMP].key_count[KEY_PRESS][Key_E] % 4) // E键设置发射模式
    {
    case 0:
        shoot_cmd_send.load_mode = LOAD_STOP;
        break;
    case 1:
        shoot_cmd_send.load_mode = LOAD_1_BULLET;
        break;
    case 2:
        shoot_cmd_send.load_mode = LOAD_3_BULLET;
        break;
    default:
        shoot_cmd_send.load_mode = LOAD_BURSTFIRE;
        break;
    }
    switch (rc_data[TEMP].key_count[KEY_PRESS][Key_R] % 2) // R键开关弹舱
    {
    case 0:
        shoot_cmd_send.lid_mode = LID_OPEN;
        break;
    default:
        shoot_cmd_send.lid_mode = LID_CLOSE;
        break;
    }
    switch (rc_data[TEMP].key_count[KEY_PRESS][Key_F] % 2) // F键开关摩擦轮
    {
    case 0:
        shoot_cmd_send.friction_mode = FRICTION_OFF;
        break;
    default:
        shoot_cmd_send.friction_mode = FRICTION_ON;
        break;
    }
    switch (rc_data[TEMP].key_count[KEY_PRESS][Key_C] % 4) // C键设置底盘速度
    {
    case 0:
        chassis_cmd_send.chassis_speed_buff = 40;
        break;
    case 1:
        chassis_cmd_send.chassis_speed_buff = 60;
        break;
    case 2:
        chassis_cmd_send.chassis_speed_buff = 80;
        break;
    default:
        chassis_cmd_send.chassis_speed_buff = 100;
        break;
    }
    switch (rc_data[TEMP].key[KEY_PRESS].shift) // 待添加 按shift允许超功率 消耗缓冲能量
    {
    case 1:

        break;

    default:

        break;
    }

    key_count = rc_data[TEMP].key_count[KEY_PRESS][Key_G]; // 切换发弹许可模式，上电后默认关闭发弹，按G后解锁发弹。

    keyboard_speed = KEYBOARD_CHASSIS_BASE_SPEED *
                     (float)chassis_cmd_send.chassis_speed_buff * 0.01f;
    if (rc_data[TEMP].key[KEY_PRESS].shift)
        keyboard_speed *= KEYBOARD_SHIFT_SPEED_SCALE;

    chassis_cmd_send.vx = rc_data[TEMP].key[KEY_PRESS].d * keyboard_speed -
                          rc_data[TEMP].key[KEY_PRESS].a * keyboard_speed;
    chassis_cmd_send.vy = rc_data[TEMP].key[KEY_PRESS].w * keyboard_speed -
                          rc_data[TEMP].key[KEY_PRESS].s * keyboard_speed;

    if (key_count != keyboard_shoot_last_key_count)
        keyboard_shoot_allowed = !keyboard_shoot_allowed;
    keyboard_shoot_last_key_count = key_count;

    keyboard_shoot_fire_active = 0;
    if (!keyboard_shoot_allowed)
    {
        shoot_cmd_send.shoot_mode = SHOOT_OFF;
        shoot_cmd_send.friction_mode = FRICTION_OFF;
        shoot_cmd_send.load_mode = LOAD_STOP;
    }
    else if (rc_data[TEMP].mouse.press_l)
    {
        // The left mouse button reuses the friction-wheel start action and adds feeding.
        shoot_cmd_send.shoot_mode = SHOOT_ON;
        shoot_cmd_send.friction_mode = FRICTION_ON;
        shoot_cmd_send.load_mode = LOAD_BURSTFIRE;
        shoot_cmd_send.shoot_rate = 8;
        keyboard_shoot_fire_active = 1;
    }
    else
    {
        // F controls pre-spin; feeding is only enabled by the left mouse button.
        shoot_cmd_send.shoot_mode = shoot_cmd_send.friction_mode == FRICTION_ON
                                         ? SHOOT_ON
                                         : SHOOT_OFF;
        shoot_cmd_send.load_mode = LOAD_STOP;
    }
}

/**
 * @brief 左开关[中]视觉自瞄(改动清单C-绝对角直导). 视觉端(tongjiceshi)经 SP 下发
 *        yaw/pitch 为【世界系绝对角度】(含目标角与机械偏差补偿, 视觉端已用云台四元数
 *        旋转融合当前姿态), 故直接作为云台/底盘目标下发, 禁止再叠加自身 INS 基准
 *        (绝对角 + INS 会双倍偏). 符号仍在消费口取反(见 VISION_YAW_SIGN).
 *        yaw 得到云台绝对目标后经 CAN1 0x350 发底盘板执行(底盘 yaw 环跟随该角度);
 *        pitch 云台板本地闭环(经 gimbal_cmd_send.pitch 送至云台角度环).
 *        gimbal_mode 仅由右开关决定(GYRO/FREE), 视觉 mode 仅由左开关[中]门控, 两路不可混淆.
 */
static void VisionAimSet(void)
{
    const SP_VisionToGimbal_t *rx_sp = SPProtocolGetRecv();

    // VarScope 门控观测: 先记录 mode 与原始 yaw, 再走分支, 便于定位视觉"能收到但云台不动"
    dbg_vision_mode = (rx_sp == NULL) ? -1.0f : (float)rx_sp->mode;
    dbg_vision_yaw_raw = (rx_sp == NULL) ? 0.0f : rx_sp->yaw;
    // VarScope 帧龄观测: 距上一帧有效视觉帧的毫秒数(HAL_GetTick - 帧到达时刻)
    dbg_vision_frame_age_ms = (float)(HAL_GetTick() - sp_rx_tick_ms);

    // 掉帧/从未收到有效帧/视觉离线(Daemon 25ms 未喂狗)时云台保持上一周期目标, 掉帧不导致跳变;
    // 射击侧: 立即停止拨弹(load_mode=LOAD_STOP), 杜绝旧连发指令残留导致无差别出弹;
    // 摩擦轮保留当前状态(开火中掉线则继续预转, 不发射弹丸, 视觉重连后可立即出弹;
    // 若本就未开火则维持关闭), 兼顾安全与响应速度.
    if (rx_sp == NULL || !SPProtocolIsOnline())
    {
        // 非视觉分支: 清零速度/加速度前馈防残留注入
        gimbal_cmd_send.yaw_vel = 0.0f;
        gimbal_cmd_send.yaw_acc = 0.0f;
        dbg_vision_yaw_vel = 0.0f; // VarScope: 未收到有效帧/视觉离线, 前馈清零
        dbg_vision_yaw_acc = 0.0f;
        gimbal_cmd_send.pitch_vel = 0.0f; // pitch 视觉前馈同步清零(离线不得残留注入)
        gimbal_cmd_send.pitch_acc = 0.0f;
        dbg_vision_pitch_vel = 0.0f;
        dbg_vision_pitch_acc = 0.0f;
        shoot_cmd_send.load_mode = LOAD_STOP;
        return;
    }

    // mode==0(视觉不控制): 云台保持上一周期目标, 射击侧不动(保持当前状态)
    if (rx_sp->mode == 0)
    {
        // 非视觉分支: 清零速度/加速度前馈防残留注入
        gimbal_cmd_send.yaw_vel = 0.0f;
        gimbal_cmd_send.yaw_acc = 0.0f;
        dbg_vision_yaw_vel = 0.0f; // VarScope: 视觉 mode==0 不控制, 前馈清零
        dbg_vision_yaw_acc = 0.0f;
        gimbal_cmd_send.pitch_vel = 0.0f; // pitch 视觉前馈同步清零(待机不得残留注入)
        gimbal_cmd_send.pitch_acc = 0.0f;
        dbg_vision_pitch_vel = 0.0f;
        dbg_vision_pitch_acc = 0.0f;
        return;
    }

    // mode==1(控制云台不开火) / mode==2(控制云台且开火): 云台均跟随视觉目标.
    // 开火完全由上位机(视觉端) mode 决定, 不再由遥控器拨轮触发:
    //   mode==1: 云台跟随 + 显式停射击(摩擦轮/拨弹全关);
    //   mode==2: 云台跟随 + 开火(摩擦轮预转 + 拨弹连发, 射频 8 发/s);
    //   拨轮 dial 不再参与本分支(开火权移交上位机), 急停仍由 EmergencyHandler 保留.
    // yaw方向符号只在消费口取反(陀螺仪yaw坐标与视觉坐标系相反)
    // pitch方向符号: 按实测改为不取反, 与 yaw 反号(视觉下发 pitch 与云台本地 pitch 同向)
    static const float VISION_YAW_SIGN = -1.0f;
    static const float VISION_PITCH_SIGN = 1.0f;

    // yaw: 绝对目标(rad -> deg)直接下发, 由底盘板执行; 视觉已含当前姿态融合, 不再叠 INS
    gimbal_cmd_send.yaw = VISION_YAW_SIGN * rx_sp->yaw * RAD_2_DEGREE;
    dbg_vision_yaw_cmd = VISION_YAW_SIGN * rx_sp->yaw * RAD_2_DEGREE; // VarScope: 视觉SP下发yaw命令(deg)
    // yaw 速度前馈: 视觉下发(rad/s) -> deg/s(与底盘速度环反馈 yaw_gyro 同域), 经 0x350 透传底盘
    gimbal_cmd_send.yaw_vel = VISION_YAW_SIGN * rx_sp->yaw_vel * RAD_2_DEGREE;
    // yaw 加速度前馈: 视觉下发(rad/s^2) 原样透传, 经 0x350 送底盘电流前馈(K_ACC_YAW 待标定)
    gimbal_cmd_send.yaw_acc = VISION_YAW_SIGN * rx_sp->yaw_acc;
    // VarScope: 记录实际下发的前馈量(与 gimbal_cmd_send 同源, 便于与底盘侧 dbg_yaw_ff_v_ref/dbg_yaw_ff_acc 对齐)
    dbg_vision_yaw_vel = gimbal_cmd_send.yaw_vel; // deg/s(已取反)
    dbg_vision_yaw_acc = gimbal_cmd_send.yaw_acc; // rad/s^2(已取反)
    // pitch: 绝对目标(rad -> deg)直接下发, 送云台角度环闭环; 不再叠 INS.Pitch
    //        软件限幅由云台 app(gyro_fdb PITCH)统一处理; 方向按 VISION_PITCH_SIGN(当前 +1, 不取反)
    gimbal_cmd_send.pitch = VISION_PITCH_SIGN * rx_sp->pitch * RAD_2_DEGREE;
    // pitch 速度前馈: 视觉下发(rad/s) 原样透传, 不乘 RAD_2_DEGREE.
    //   原因: 该前馈在云台板本地注入 pitch 速度环(SPEED_FEEDFORWARD), 而云台速度环反馈是
    //   IMU Gyro(rad/s), 两者必须同域; yaw 前馈走底盘、底盘反馈 yaw_gyro 为 deg/s, 故只有
    //   yaw 侧做 rad->deg 转换.
    //   符号沿用 VISION_PITCH_SIGN, 与上面的 pitch 角度目标保持一致(同一坐标变换).
    gimbal_cmd_send.pitch_vel = VISION_PITCH_SIGN * rx_sp->pitch_vel; // rad/s, 与云台速度环反馈 Gyro(rad/s) 同域, 不做 rad->deg
    // pitch 加速度前馈: 视觉下发(rad/s^2) 原样透传, 由 gimbal app 乘 PITCH_FF_ACC_GAIN 并
    //   门控/限幅后注入末端电流前馈(CURRENT_FEEDFORWARD), 同样不做 rad->deg.
    gimbal_cmd_send.pitch_acc = VISION_PITCH_SIGN * rx_sp->pitch_acc; // rad/s^2, 供末端电流前馈
    // VarScope: 记录实际下发的 pitch 前馈量(与 gimbal_cmd_send 同源, 便于与云台侧
    //   dbg_pitch_ff_v_ref/dbg_pitch_ff_acc/dbg_pitch_speed_ff 对照).
    dbg_vision_pitch_vel = gimbal_cmd_send.pitch_vel; // rad/s(已含 VISION_PITCH_SIGN)
    dbg_vision_pitch_acc = gimbal_cmd_send.pitch_acc; // rad/s^2(已含 VISION_PITCH_SIGN)
    dbg_vision_pitch = rx_sp->pitch;                                                       // VarScope: 视觉SP下发pitch原始值(rad)
    dbg_vision_pitch_cmd = VISION_PITCH_SIGN * rx_sp->pitch * RAD_2_DEGREE;                // VarScope: 视觉SP下发pitch命令(deg)

    // 开火与否由上机位 mode 决定:
    if (rx_sp->mode == 2)
    {
        // 视觉端已判定可开火(tracking 且 plan.fire): 摩擦轮预转 + 拨弹连发
        shoot_cmd_send.shoot_mode = SHOOT_ON;
        shoot_cmd_send.friction_mode = FRICTION_ON;
        shoot_cmd_send.load_mode = LOAD_BURSTFIRE;
        shoot_cmd_send.shoot_rate = 8;
        shoot_cmd_send.bullet_speed = SMALL_AMU_30; // 自瞄固定 18m/s 弹速档(摩擦轮 FRICTION_SPEED_REF_18 = 20000 deg/s)
    }
    else
    {
        // mode==1: 云台跟随但显式停射击, 杜绝旧指令残留连发
        shoot_cmd_send.shoot_mode = SHOOT_OFF;
        shoot_cmd_send.friction_mode = FRICTION_OFF;
        shoot_cmd_send.load_mode = LOAD_STOP;
    }
}

/**
 * @brief  紧急停止,包括遥控器左上侧拨轮打满/重要模块离线/双板通信失效等
 *         停止的阈值'300'待修改成合适的值,或改为开关控制.
 *
 * @todo   后续修改为遥控器离线则电机停止(关闭遥控器急停),通过给遥控器模块添加daemon实现
 *
 */
/* 小陀螺: VR6 (CH6) 旋钮 → CHASSIS_ROTATE。 13 52.2 53.87
 * 使能(SwB 上)时生效: 只认负向 vr6 < -200 → 小陀螺, 幅值→转速 (满偏 -660 → -200°/s)。
 * 在三个模式函数之后、EmergencyHandler 之前调用: SwB 下 / 急停时 EmergencyHandler 会再覆盖成 ZERO_FORCE。 */
#define VR6_SPIN_THRESHOLD 200.0f
#define ROTATE_WZ_MAX      200.0f   /* 400 -> 200: 小陀螺转速降一半 */
static void SpinFromVr6(void)
{
    dbg_rc_vr6 = (float)rc_data[TEMP].rc.vr6;
    if (switch_is_down(rc_data[TEMP].rc.switch_right))
        return; /* 失能档: 不碰 chassis_mode, 交给 EmergencyHandler 置 ZERO_FORCE */
    if (rc_data[TEMP].rc.vr6 < -VR6_SPIN_THRESHOLD) // 只负向触发 (正向不触发)
    {
        chassis_cmd_send.chassis_mode = CHASSIS_ROTATE;
        chassis_cmd_send.chassis_rotate_wz = (float)rc_data[TEMP].rc.vr6 / 660.0f * ROTATE_WZ_MAX;
    }
    else
    {
        chassis_cmd_send.chassis_mode = CHASSIS_NO_FOLLOW;
        chassis_cmd_send.chassis_rotate_wz = 0.0f;
    }
}

static void EmergencyHandler()
{
    if (!RemoteControlIsOnline() || rc_data[TEMP].rc.dial > 300)
        robot_state = ROBOT_STOP;
    else if (switch_is_up(rc_data[TEMP].rc.switch_right))
        robot_state = ROBOT_READY;

    if (robot_state == ROBOT_STOP || switch_is_down(rc_data[TEMP].rc.switch_right))
    {
        gimbal_cmd_send.gimbal_mode = GIMBAL_ZERO_FORCE;
        chassis_cmd_send.chassis_mode = CHASSIS_ZERO_FORCE;
        shoot_cmd_send.shoot_mode = SHOOT_OFF;
        shoot_cmd_send.friction_mode = FRICTION_OFF;
        shoot_cmd_send.load_mode = LOAD_STOP;
    }
}

#ifdef GIMBAL_BOARD
/**
 * @brief 遥控原始值转发: 帧格式与 CANComm 协议完全一致(head+datalen+data+crc8(data)+tail),
 *        底盘板 CANComm(0x352) 可直接解包; 12 字节数据 + 4 字节帧头 = 16 字节, 分 2 包 8 字节发送
 */
static void RcTransSend(void)
{
    static uint8_t raw[sizeof(RC_Trans_Data_s) + CAN_COMM_OFFSET_BYTES];
    static uint8_t crc8;
    static uint8_t send_len;

    raw[0] = CAN_COMM_HEADER;
    raw[1] = sizeof(RC_Trans_Data_s);
    memcpy(raw + 2, &rc_trans_send, sizeof(RC_Trans_Data_s));
    crc8 = crc_8((uint8_t *)&rc_trans_send, sizeof(RC_Trans_Data_s));
    raw[2 + sizeof(RC_Trans_Data_s)] = crc8;
    raw[sizeof(RC_Trans_Data_s) + CAN_COMM_OFFSET_BYTES - 1] = CAN_COMM_TAIL;

    for (size_t i = 0; i < sizeof(RC_Trans_Data_s) + CAN_COMM_OFFSET_BYTES; i += 8)
    {
        send_len = sizeof(RC_Trans_Data_s) + CAN_COMM_OFFSET_BYTES - i >= 8 ? 8 : sizeof(RC_Trans_Data_s) + CAN_COMM_OFFSET_BYTES - i;
        CANSetDLC(rc_can_tx, send_len);
        memcpy(rc_can_tx->tx_buff, raw + i, send_len);
        CANTransmit(rc_can_tx, 1);
    }
}
#endif

/* 机器人核心控制任务,200Hz频率运行(必须高于视觉发送频率) */
void RobotCMDTask()
{
   // BMI088Acquire(bmi088_test,&bmi088_data) ;
    // 从其他应用获取回传数据
#ifdef ONE_BOARD
    SubGetMessage(chassis_feed_sub, (void *)&chassis_fetch_data);
#endif // ONE_BOARD
#ifdef GIMBAL_BOARD
    chassis_fetch_data = *(Chassis_Upload_Data_s *)CANCommGet(cmd_can_comm);
#endif // GIMBAL_BOARD
    SubGetMessage(shoot_feed_sub, &shoot_fetch_data);
    SubGetMessage(gimbal_feed_sub, &gimbal_fetch_data);

    // 根据gimbal的反馈值计算云台和底盘正方向的夹角,不需要传参,通过static私有变量完成
    CalcOffsetAngle();
    // 根据遥控器左侧开关,确定当前使用的控制模式为遥控器调试/键鼠/视觉
    if (switch_is_down(rc_data[TEMP].rc.switch_left)) // 遥控器左侧开关状态为[下],遥控器控制
        RemoteControlSet();
    else if (switch_is_up(rc_data[TEMP].rc.switch_left)) // 遥控器左侧开关状态为[上],键盘控制
        MouseKeySet();
    else // 遥控器左侧开关状态为[中],视觉自瞄(触发源=左[中], 改动清单C)
        VisionAimSet();

    // 非视觉档位兜底: 左开关离开[中]后 VisionAimSet 整段不再执行, gimbal_cmd_send 中上一帧
    // 视觉下发的 pitch 速度/加速度前馈会永久残留 —— 云台侧 pitch_speed_ff / pitch_acc_ff 每拍
    // 都按 gimbal_cmd_recv 重算, 残留值会表现为"没开视觉却在自动俯仰/持续压电流", 属安全隐患,
    // 故在此统一清零(视觉档内由 VisionAimSet 的离线/mode==0 分支负责清零).
    // 注: yaw_vel/yaw_acc 的同类残留属既有链路(云台板仅透传底盘, 由底盘侧 SP 超时机制清零),
    //     不在本次 pitch 改动范围内, 未改动.
    if (!switch_is_mid(rc_data[TEMP].rc.switch_left))
    {
        gimbal_cmd_send.pitch_vel = 0.0f;
        gimbal_cmd_send.pitch_acc = 0.0f;
    }

#if YAW_STEP_TEST_ENABLE
    YawStepTestSet(switch_is_up(rc_data[TEMP].rc.switch_left));
#endif

    gimbal_cmd_send.pitch = LimitPitchTarget(gimbal_cmd_send.pitch);

    SpinFromVr6();      // VR6 (CH6) → 小陀螺 (须在模式函数之后、EmergencyHandler 之前)

    EmergencyHandler(); // 处理模块离线和遥控器急停等紧急情况

    // SP 协议上报模式仅由左开关[中]门控(视觉mode); 云台 gimbal_mode 由右开关决定, 两路不可混淆
    SPProtocolSetMode(switch_is_mid(rc_data[TEMP].rc.switch_left) ? 1 : 0);

    // VarScope 桥接: 实测接收频率(无条件刷新, 与左开关档位无关, 便于任意模式下观测链路)
    dbg_vision_rx_freq_hz = sp_rx_freq_hz;
    dbg_vision_rx_dt_ms = sp_rx_dt_ms;
    dbg_vision_rx_dt_max_ms = sp_rx_dt_max_ms;
    dbg_vision_rx_frame_cnt = sp_rx_frame_cnt;
    // 弹速上报: 裁判系统已反馈真实弹速(>0.5 m/s)时上报真实值, 否则维持占位 15
    if (dbg_bullet_speed > 0.5f)
        SPProtocolSetBullet(dbg_bullet_speed, 0);
    else
        SPProtocolSetBullet(15.0f, 0);

    // 设置视觉发送数据,还需增加加速度和角速度数据
    // VisionSetFlag(chassis_fetch_data.enemy_color,,chassis_fetch_data.bullet_speed)

    // 推送消息,双板通信,视觉通信等
    // 其他应用所需的控制数据在remotecontrolsetmode和mousekeysetmode中完成设置
#ifdef ONE_BOARD
    PubPushMessage(chassis_cmd_pub, (void *)&chassis_cmd_send);
#endif // ONE_BOARD
#ifdef GIMBAL_BOARD
    CANCommSend(cmd_can_comm, (void *)&chassis_cmd_send);

    // 遥控原始值转发: 串口回调持续刷新 rc_data[TEMP].rc.*, 每周期打包经 0x352 发底盘板供 dbg_rc_* 观测
    rc_trans_send.rocker_l_ = rc_data[TEMP].rc.rocker_l_;
    rc_trans_send.rocker_l1 = rc_data[TEMP].rc.rocker_l1;
    rc_trans_send.rocker_r_ = rc_data[TEMP].rc.rocker_r_;
    rc_trans_send.rocker_r1 = rc_data[TEMP].rc.rocker_r1;
    rc_trans_send.dial      = rc_data[TEMP].rc.dial;
    rc_trans_send.switch_left  = rc_data[TEMP].rc.switch_left;
    rc_trans_send.switch_right = rc_data[TEMP].rc.switch_right;
    RcTransSend();
#endif // GIMBAL_BOARD
    PubPushMessage(shoot_cmd_pub, (void *)&shoot_cmd_send);
    PubPushMessage(gimbal_cmd_pub, (void *)&gimbal_cmd_send);
}
