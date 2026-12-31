#include "shoot.h"
#include "robot_def.h"

#include "dji_motor.h"
#include "message_center.h"
#include "bsp_dwt.h"
#include "general_def.h"
#include "can_comm.h"
#include "remote_control.h"
#include "SEGGER_RTT.h" // [新增] SEGGER RTT:把数据经 SWD 输出?VOFA+ (工程里已编译?
#include "ins_task.h"   // [新增] INS_GetAttitudePtr():读云?Pitch,测打弹后仰幅?
#include <math.h> // [移植] fabsf(),供摩擦轮转速取绝对值使?
/* 对于双发射机构的机器?将下面的数据封装成结构体即可,生成两份shoot应用实例 */
static DJIMotorInstance *friction_l, *friction_r;
static DJIMotorInstance *m2006_l, *m2006_r;
static CANCommInstance *shoot_can_comm;
/* 板间通信监测: 1 = 收到云台板 0x313 发射回传 */
volatile uint8_t comm_shoot_online = 0;

static Publisher_t *shoot_pub;
static Shoot_Ctrl_Cmd_s shoot_cmd_recv; // 来自cmd的发射控制信息
static Subscriber_t *shoot_sub;
static Shoot_Upload_Data_s shoot_feedback_data; // 来自底盘的回传(拨盘角度/转速/电流)
float friction_l_speed;

/* ==================== [移植] 摩擦轮监测变??varscope 观察) ==================== */
/* 来源:旧框?basic_framework-master/application/shoot/shoot.c,适配到本项目(can_comm + M3508双摩擦轮).
 * 必须 volatile + 文件级作用域,否则 -flto 优化?varscope 搜索不到.
 * 采样?= ShootTask 频率,单位均为 ??aps). */
volatile float friction_l_speed_abs = 0.0f;      // 左摩擦轮转?绝对?
volatile float friction_r_speed_abs = 0.0f;      // 右摩擦轮转?绝对?
volatile float friction_speed_diff = 0.0f;       // 转速差 = ?- ?(正?左轮更快)
volatile float friction_l_speed_raw = 0.0f;      // 左摩擦轮带符号转?判断实际转向)
volatile float friction_r_speed_raw = 0.0f;      // 右摩擦轮带符号转速
volatile float friction_l_current = 0.0f;        // 左摩擦轮实际电流(诊断反馈链)
volatile float friction_r_current = 0.0f;        // 右摩擦轮实际电流
volatile float friction_l_temp = 0.0f;           // 左摩擦轮温度(判断是否堵转发热)
volatile float friction_r_temp = 0.0f;           // 右摩擦轮温度
volatile float friction_target_speed_abs = 0.0f; // 当前目标转速参?
/* 左轮偏置 (转子 °/s): 过弹时左轮稳定比右轮多掉, 给左轮目标加一点补回来。
 * 3500 时过弹段 D 已基本调平(avgD≈−32); 按摩擦轮设计指南「自旋影响小 / 轮速差有代价」
 * 先降到 2000, 现在 0 试一组: 排除"左快右慢->自旋->偏右"。0 = 关, 两轮同目标。 */
#define FRICTION_LEFT_BIAS 0.0f /* 2000 -> 0 */
/* 两个 2006 的转速 (VarScope 直读, 电机转子 °/s, 带符号: 反转时为负) */
volatile float m2006_l_speed_aps = 0.0f;
volatile float m2006_r_speed_aps = 0.0f;
volatile float m2006_speed_diff = 0.0f;      /* 转速差 = 左 - 右, °/s (带符号) */
/* ---- [新增] 单发延迟测量结果(1kHz 在 ShootLatencyDetect 里更新,见文件末尾) ---- */
volatile float   dbg_lat_ms   = -1.0f;           // 指令 -> 第一次过弹 的延迟(ms)
volatile float   dbg_lat_drop = 0.0f;            // 该次撞击的掉速幅度(转子度/秒) = max(左,右)
volatile float   dbg_lat_drop_l = 0.0f;          // 该次撞击的掉速幅度: 左轮(转子度/秒)
volatile float   dbg_lat_drop_r = 0.0f;          // 该次撞击的掉速幅度: 右轮(转子度/秒)
volatile uint8_t dbg_lat_n    = 0;               // 本次单发检测到几次【独立】过弹(已加不应期去抖)
volatile float   dbg_lat_last = -1.0f;           // 最后一次过弹的时刻(ms) —— 用来判断"多弹"还是"一颗球抖多次"
/* [1230] 每发间隔(台阶式, 每过一发就刷新一次): 上一次过弹(或触发)→本次过弹 的 ms.
 *   第 1 发 = 触发→第1发 (跟 dbg_lat_ms 同值); 之后每发 = 上一发→这一发 (连续开火 8发/s 时应 ≈125ms).
 *   连续开火打很多发时用它看"每一发", dbg_lat_ms 仍然只记"触发→第1发". */
volatile float   dbg_lat_gap_ms = -1.0f;
/* ---- [诊断] 延迟判据"卡在哪一条"的观测量 (1kHz, 只在 Kick 后的 1.5s 窗口内更新) ----
 *   dbg_lat_armed  : 1=正在观察窗口内 (打一发后若一直 0 -> 没走到 ShootLatencyKick)
 *   dbg_lat_sl_min : 窗口内左轮最小 |speed_aps| (判据要求 > LAT_MIN_SPEED)
 *   dbg_lat_sr_min : 窗口内右轮最小 |speed_aps|
 *   dbg_lat_dl_max : 窗口内左轮最大落差 dl = bl - sl (判据要求 > LAT_DROP_TH=1000)
 *   dbg_lat_dr_max : 窗口内右轮最大落差 dr = br - sr
 * 判读: armed 从未=1 -> 没 Kick; min < LAT_MIN_SPEED -> 卡 MIN_SPEED; max < 1000 -> 卡 DROP_TH */
volatile uint8_t dbg_lat_armed  = 0;
volatile float   dbg_lat_sl_min = 0.0f;
volatile float   dbg_lat_sr_min = 0.0f;
volatile float   dbg_lat_dl_max = 0.0f;
volatile float   dbg_lat_dr_max = 0.0f;
/* ---- 拨盘(loader)遥测: 云台板从 0x313 收到(底盘 DM4340), 跟 dbg_lat_ms 对齐看"过弹时拨盘速度" ---- */
volatile float   dbg_loader_angle   = 0.0f;      // 拨盘累计角度(转子度)
volatile float   dbg_loader_speed   = 0.0f;      // 拨盘转速(转子°/s)
/* [1231] 底盘拨盘状态镜像 (0x313 新增字段回传): 只接云台板就能看底盘的置零/故障/load_mode */
volatile uint8_t dbg_dial_load_mode = 0;        // 底盘收到的 load_mode (0/2/4/5)
volatile uint8_t dbg_dial_zero_state = 0;       // 自动置零状态机 (0=IDLE)
volatile uint8_t dbg_dial_zero_cnt = 0;         // 自动置零次数 (uint8 低8位, 看增减)
volatile uint8_t dbg_dial_fault_cnt = 0;        // dial_fault 次数 (uint8 低8位)
volatile uint8_t dbg_dial_fault_reason = 0;     // 最近一次 fault 原因 (0无 1反馈超时 2回零验证失败 3电机故障)
volatile uint8_t dbg_dial_dm_state = 0;         // DM4340 反馈 state (0 正常)
volatile uint8_t dbg_dial_stall_cnt = 0;        // [1231] 底盘卡滞检测触发次数 (低 8 位, 看增减)
volatile float   dbg_dial_speed_target_dps = 0.0f; // 拨盘目标转速 (拨盘侧 °/s)
volatile float   dbg_lat_dial_speed = 0.0f;      // 过弹那一刻的拨盘转速(转子°/s) —— 入射速度的代理
volatile float   dbg_lat_dial_angle = 0.0f;      // 过弹那一刻的拨盘累计角度(转子度)
volatile float   dbg_lat_dial_angle0 = 0.0f;     // [2026-12-28] 触发(Kick)那一刻的拨盘累计角度
                                                 //   → (dbg_lat_dial_angle - dbg_lat_dial_angle0) = 过弹前拨盘转了多少度
                                                 //   (按这个判断延迟里"拨盘行程"占多少: ~60° 就是走满了一格)

/* ---- [新增] 打弹时云台后仰幅度测?同样?1kHz 里采,?ShootLatencyDetect) ---- */
/* 打弹瞬间弹丸反作用力会把枪口往上顶,云台 IMU ?Pitch 会出现一个快速偏?
 * ?1kHz 记录"偏离触发时刻的最大?,就是后仰幅度(单发后坐的直观指?.
 * 判读:幅度越大 = 后坐越强/枪口上跳越明?峰值时刻能告诉你上跳有多快. */
volatile float dbg_pitch_now   = 0.0f;           // 当前 Pitch(?连续?可直接看波形)
volatile float dbg_pitch_delta = 0.0f;           // 本次单发的后仰幅??偏离初值的最大?
volatile float dbg_pitch_peak_ms = -1.0f;        // 从单发指令到后仰峰值的时间(ms)

/* ---- [诊断] 标量监测变量 ---- */
/* 用?想确?摩擦轮实际转多快"?不必用数?环形缓冲,
 *       直接?varscope 里按名字添加这几个【标量】即?
 *   - dbg_l_max / dbg_r_max : 运行期内两轮转速最大?判断是否真的到过 40000)
 *   - dbg_diff_max          : 运行期内 |转速差| 最大?判断过弹冲击有多?
 *   - dbg_fb_l_max / _r_max : 直接从【电机反馈结构体】取的最原始?交叉验证
 *                             中间变量 friction_l_speed_abs 是否正确
 *   - dbg_calls             : ShootTask 调用次数,应持续增?确认任务在跑)
 *   - dbg_l_last / dbg_t_last : 最近一次的瞬时转?/ 时间? * 全部不涉及数组与 dump 偏移,varscope 直接读即? */
volatile float dbg_l_max     = 0.0f; // friction_l_speed_abs 最大值
volatile float dbg_r_max     = 0.0f; // friction_r_speed_abs 最大值
volatile float dbg_diff_max  = 0.0f; // |friction_speed_diff| 最大值
volatile float dbg_fb_l_max  = 0.0f; // 直接从电机反馈取左轮绝对值最大值
volatile float dbg_fb_r_max  = 0.0f; // 同上, 右轮
volatile uint32_t dbg_calls  = 0;    // ShootTask 被调用的次数(应持续增?
volatile float dbg_l_last    = 0.0f; // 最近一?friction_l_speed_abs(单步快照)
volatile float dbg_t_last    = 0.0f; // 最近一?DWT_GetTimeline_ms()

/* ==================== [新增] SEGGER RTT -> VOFA+ 数据输出 ==================== */
/* 用??SWD(不用额外引脚、不?USB-TTL)把摩擦轮的运行数据送到 VOFA+.
 * 链路:固件 SEGGER_RTT_Write() -> 目标 RAM 环形缓冲(_SEGGER_RTT,1KB)
 *       -> OpenOCD 通过 SWD 读取 -> rtt server 转成 TCP -> VOFA+ ?TCP 客户端接?
 *
 * 数据格式:VOFA+ 的【JustFloat】—?N 个小?float + 4 字节帧尾 0x00 0x00 0x80 0x7F
 *          (该帧尾解释成 float ?0x7F800000 = +Inf,VOFA+ 用它切帧).
 *
 * 通道定义(顺序必须?VOFA+ 里的通道顺序一?:
 *   ch0 = friction_target_speed_abs  目标转???,正常?40000 ?0
 *   ch1 = friction_speed_diff         两轮转速差 = ?- ???
 *   ch2 = friction_l_speed_abs        左轮实际转???绝对?
 *   ch3 = friction_r_speed_abs        右轮实际转???绝对?
 *   ch4 = loader_speed                拨盘转?转子?? —?卡弹判据
 *   ch5 = loader_current              拨盘电流        —?卡弹判据(硬限幅是 5000)
 *   ch6 = shoot_rate                  当前射频档位(?? —?换算目标: shoot_rate*855
 *   ch7 = loader_angle                拨盘累计角度(转子? —?卡弹最直接判据
 *                                     【精确发数? Δ(ch7) / 855  (45输出度?9减速比)
 *   ch8 = loader_target_speed         拨盘【目标】转?转子?? —??ch4 对比即知
 *                                     拨盘速度环跟不跟得上(缺了这个就只能心?
 *   ch9  = load_mode                  连发指令 0=STOP 4=BURSTFIRE  <- 诊断"拨轮不转"
 *   ch10 = shoot_mode                 发射总开?0=OFF 1=ON        <- 诊断"拨轮不转"
 */
/* ==================== RTT 通道模式开?唯一需要改的地? ====================
 * 0 = 精简?11 通道(当前):?单发延迟 + 云台后仰",带宽 9.4kB/s,丢帧?
 * 1 = 完整?17 通道(备用):额外?摩擦轮目?两轮?拨盘转?拨盘电流/射频档位/
 *                            拨盘目标转?—?以后?最高弹频、卡?时用,带宽 14.1kB/s.
 *
 * 【怎么切换】只改下面这一个数?然后重新编译烧录即可.
 * 【重要保证】ch0~ch10 在两种模式下含义【完全一致?完整版只是把多出来的 6 ? *             接在 ch11~ch16 后面. 所以切换时 VOFA+ 里原来的 11 条曲线不用动,
 *             只需把通道数改?17 并补 6 条新曲线. */
#define RTT_FULL_CHANNELS 1

#if RTT_FULL_CHANNELS
#define RTT_NUM_CH 15   /* 15 通道 = 64 字节/帧, 200Hz 约 12.8kB/s */
#else
#define RTT_NUM_CH 12   /* 12 通道 = 52 字节/帧, 200Hz 约 10.2kB/s */
#endif
static float rtt_frame[RTT_NUM_CH + 1]; // 最后 1 个 float 位置放帧尾
/* [新增] 拨盘目标转速的换算常数.
 * 底盘 shoot.c 里的算法?
 *     ref(转子?? = shoot_rate * 360 * REDUCTION_RATIO_LOADER / 8
 * 这里为了?目标?也画?VOFA+, 必须在云台侧复现同一个算?
 * 【坑】云台板 robot_def.h 里的 REDUCTION_RATIO_LOADER ?36.0f(2006 拨盘的配?,
 *       而底盘实际用的是 3508 拨盘?19.0f, 两者不一? 所以这里【必须硬编码 19.0f?
 *       不能直接?REDUCTION_RATIO_LOADER, 否则目标值会虚高 1.89 ?
 *       若以后底盘改了减速比或每圈弹位数, 这两个常数必须同步修? */
#define LOADER_ROTOR_RATIO      38.0f  // 底盘拨盘实际总减速比(19:1 减速箱 × 2:1 齿轮,实机标定,须与底盘一?
#define LOADER_SLOTS_PER_ROUND   8.0f  // 拨盘每圈弹位?实测 8 ?

void RttSend(void)
{
    /* ==================== 精简?11 通道 ====================
     * ?17 通道精简而来,目的是把带宽?14.1kB/s 降到 9.4kB/s
     * (SWD 实测?18kB/s,RTT 缓冲只有 1024 字节 -> 通道越多丢帧越狠).
     * 去掉的都?本阶段用不上"?
     *   - ?ch0 摩擦轮目标转?  : 单发测试时恒?40000,?ch9/ch10 即可判断有没有开
     *   - ?ch1 两轮转速差       : 只在测同步性时?     *   - ?ch4 拨盘转?        : ?ch2(累计角度)做差分即可替?     *   - ?ch5 拨盘电流         : 判卡弹用,本阶段不需?     *   - ?ch6 射频档位         : 单发模式无关(恒为默认?
     *   - ?ch8 拨盘目标转?    : 只对连发有意?     * 以后要测"弹频/卡弹"?把上面几个补回去再把 RTT_NUM_CH 加上即可.
     *
     * 新通道定义:
     *   ch0  load_mode     : 0=?1=反转 2=单发 3=三发 4=连发  —?判断单发指令有没有发出去
     *   ch1  shoot_mode    : 0=急停 1=正常                        —?0 的时候拨盘一定不?     *   ch2  loader_angle  : 拨盘累计角度(转子?                —?一发应?~1710,不涨=卡住
     *   ch3  pitch_now     : 云台当前 Pitch(?                  —?连续?看后仰波?     *   ch4  pitch_delta   : 本次单发的后仰幅??              —?核心:单发后坐上跳多少
     *   ch5  pitch_peak_ms : 指令->后仰峰值的时间(ms)            —?上跳来得多快
     *   ch6  lat_ms        : 指令->出弹的延?ms,-1=本发没测?  —?核心:单发延迟
     *   ch7  lat_drop      : 过弹造成的掉速幅?                 —?>1000 才可?     *   ch8  lat_n         : 本次单发检测到几次过弹              —?1=正常 2=确实出了两发
     *   ch9  friction_l    : 左摩擦轮实际转?                   —?验证 ch7 的掉速是真的
     *   ch10 friction_r    : 右摩擦轮实际转?                   —?两轮同时掉才是真?     * ======================================================== */
    rtt_frame[0]  = (float)shoot_cmd_recv.load_mode;                        // ch0
    rtt_frame[1]  = (float)shoot_cmd_recv.shoot_mode;                       // ch1
    rtt_frame[2]  = shoot_feedback_data.loader_angle;                       // ch2
    rtt_frame[3]  = dbg_pitch_now;                                          // ch3
    rtt_frame[4]  = dbg_pitch_delta;                                        // ch4
    rtt_frame[5]  = dbg_pitch_peak_ms;                                      // ch5
    rtt_frame[6]  = dbg_lat_ms;                                             // ch6
    rtt_frame[7]  = dbg_lat_drop;                                           // ch7
    rtt_frame[8]  = (float)dbg_lat_n;                                       // ch8
    rtt_frame[9]  = friction_l_speed_abs;                                   // ch9
    rtt_frame[10] = friction_r_speed_abs;                                   // ch10
    /* [新增] ch11 = 最后一次过弹的时刻.
     * 用途:配合 ch6(第一次过弹的时刻) 判断"真的多弹"还是"一颗球被抖成多次":
     *   ch11 - ch6 ≈ 0~50ms   -> 同一颗球(不应期内),实际只出了 1 发;
     *   ch11 - ch6 = 几百 ms  -> 确实间隔着出了多发。 */
    rtt_frame[11] = dbg_lat_last;                                           // ch11

#if RTT_FULL_CHANNELS
    /* ---- 完整版额外 3 个通道(ch12~ch14) ----
     * [改 2026-11-21] 按要求去掉三个通道, 把带宽让给剩下的:
     *   删 · 摩擦轮目标转速(恒为 40000, 无信息量)
     *   删 · 两轮转速差(只在单独测同步性时才需要)
     *   删 · 射频档位(单发模式恒为 20, 连发才用)
     *   结果: 通道 18 -> 15, 帧长 76 -> 64 字节, 帧率约 60 -> 70 fps.
     *   注意: 原来的 ch14/ch15/ch17 现在依次变成 ch12/ch13/ch14, VOFA 里要重配.
     *   另外底盘现在有独立的 6 通道 RTT(180fps, 不经过CAN), 拨盘数据建议从那边看. */
    rtt_frame[12] = shoot_feedback_data.loader_speed;                       // ch12 拨盘转速(转子度/秒)
    rtt_frame[13] = shoot_feedback_data.loader_current;                     // ch13 拨盘电流
    rtt_frame[14] = shoot_cmd_recv.shoot_rate * 360.0f
                    * LOADER_ROTOR_RATIO / LOADER_SLOTS_PER_ROUND;          // ch14 拨盘目标转速
#endif

    /* 帧尾:写入 0x7F800000(+Inf),内存里就?00 00 80 7F */
    ((uint32_t *)rtt_frame)[RTT_NUM_CH] = 0x7F800000u;

    /* 通道0;写不下就丢帧,不阻?*/
    (void)SEGGER_RTT_Write(0, rtt_frame, sizeof(rtt_frame));
}

/* ==================== [新增] 单发延迟测量(1kHz) ==================== */
/* 背景:弹丸撞过摩擦轮时,轮速只?1~3ms 内骤? VOFA+ ?RTT 流只有约 105fps
 *       (每帧 9.5ms),CSV 里几乎抓不到 -> 无法从离线数据算延迟.
 * 做法:把检测放?1kHz ?MotorControlTask ?robot_task.h 调用),?3ms 的历史窗? *       做比?两轮【同时】骤?>1000 转子??且转速还?30000 以上,判定为一次过?
 *       锁存"从单发指令到过弹"的时间差,再作?RTT 通道(ch11~ch13)发出?
 * 判读:
 *   ch11 = 延迟(ms).  预期 300~700ms(拨盘行程 250~400ms + 球从拨盘飞到摩擦?30~150ms)
 *   ch12 = 掉速幅?  >1000 才可?若只有几?说明是摩擦轮降速滑行导致的误触? *   ch13 = 过弹次数.  1=正常;2=这一发确实出了两?可以直接用来统计"偶尔两发"的概?) */
/* [改] 基线从"3ms 前的差"改成"最近 10ms 峰保滑窗".
 * 原因:原来 dl = 3ms 前的值 - 当前值, 只对【1~3ms 的陡降】敏感.
 *       而实机有大量"球被慢慢拖进轮隙"的情况(实测凹陷 400~800ms, 每 1ms 只掉二三十),
 *       3ms 窗里永远差不到 1000 -> 那一发 ch6 就一直是 -1, 统计被迫丢掉这些样本,
 *       等于【专挑陡降的发来算延迟】, 结果天然偏乐观、σ 也失真.
 * 峰保滑窗的好处: 陡降和慢拖都能抓到, 而且抓到的是"累计跌破基线 1000"的起点. */
#define LAT_BASE_N        10            /* 10 个 1ms 拍 = 10ms 滑窗 */
#define LAT_CONFIRM_TICKS 2             /* [新增] 连续 2 拍满足才算一次过弹(滤掉单拍毛刺) */
static uint8_t lat_armed     = 0;       // 1=正在观察
static float   lat_t0        = 0.0f;    // 指令时刻
static float   lat_win_l[LAT_BASE_N] = {0.0f};  // [改] 左轮最近 10 个 1ms 采样
static float   lat_win_r[LAT_BASE_N] = {0.0f};  // [改] 右轮同上
static uint8_t lat_win_i     = 0;
static uint8_t lat_pend_cnt  = 0;       // [新增] 连续满足阈值的拍数
static float   lat_pend_t0   = 0.0f;    // [新增] 本段候选的起点(相对指令, ms)
static float   lat_evt_max   = 0.0f;    // 本段事件内的最大跌幅 (max(左,右))
static float   lat_evt_max_l = 0.0f;    // 本段事件内左轮的最大跌幅
static float   lat_evt_max_r = 0.0f;    // 本段事件内右轮的最大跌幅
static uint8_t lat_run_ok    = 0;       // [新增] 本段是否已确认通过
static uint8_t lat_quiet_ok  = 0;       // [1231] 假过弹门控: Kick 后是否已"安静"过 (dl 小)
static uint8_t lat_quiet_cnt = 0;       // [1231] 连续安静拍数
/* [1230] 每发间隔测量用: lat_last_evt_t = 最近一次过弹相对 lat_t0 的时刻(ms);
 *   lat_prev_evt_abs = 最近一次过弹(或触发)的绝对时刻(DWT ms) → gap = 本发绝对时刻 − 它.
 *   同时把 1.5s 观察窗改成"最近一次过弹后再等 1.5s" → 连续开火时窗一直续, 不会 1.5s 后就停测. */
static float   lat_last_evt_t = 0.0f;
static float   lat_prev_evt_abs = 0.0f;

/* 打弹后仰幅度测量(1kHz,与延迟测量共用同一个观察窗口和 lat_t0) */
static float   pitch_p0      = 0.0f;    // 触发时刻的 Pitch(基准)
static attitude_t *imu_att   = 0;       // IMU 姿态指针(INS_GetAttitudePtr)
static float   last_hit_ms   = -1.0e9f; // 上次过弹的时刻(用于不应期去抖)

/* [改] 删掉 LAT_LOOKBACK(3ms 回溯), 改用上面的 LAT_BASE_N 峰保滑窗 */
#define LAT_DROP_TH      1000.0f    /* 两轮同时掉 >1000 转子度/秒 才算过弹(滑行只有几十) */
/* [2026-12-28] 摩擦轮 30m/s 档目标 30000→28000 (FRICTION_SPEED_REF_30=28000):
 * 原门槛 30000 永远不满足 (sl/sr 是掉速后的值, 只会更低) → 延迟永远收不到(dbg_lat_ms=-1, n=0);
 * 降到 20000 (允许从 28000 掉到 20000 以内, 给过弹掉速留 8000 余量), 仍然远高于停转/滑行段.
 * [1230] 固定 20000 只适配 30m/s 档: 18m/s 档目标正好 20000 (严格 > 不成立), 15m/s 档目标 5000 → 永远测不到.
 * 改成当前摩擦轮目标转速(friction_target_speed_abs)的 70%: 30档→19600, 18档→14000, 15档→3500. */
#define LAT_MIN_SPEED_FRAC 0.7f
#define LAT_WINDOW_MS    1500.0f    /* 指令后只观察 1.5s */
/* [新增] 不应期:一次过弹(球穿过摩擦轮约 2~5ms)会在轮速上留下多次瞬态,
 *        原来不加去抖会把【一颗球】计成 2~5 次。50ms 内只算一次。
 *        判读:ch8 变成 1 或 2 才可信;若 ch11(dbg_lat_last) - ch6(dbg_lat_ms) 很小(<50ms)
 *              说明本来就是一颗球;若相差几百毫秒,那就是真的出了多发。 */
#define LAT_REFRACTORY_MS  50.0f
/* [新增] 后仰只观察前 500ms:实测 1.5s 窗口里操作手一直在动云台(Pitch 可从 2.5 变到 11),
 *        会把"人手移动"误当成后坐峰值。后坐的峰值一般在 100~300ms 内出现。 */
#define PITCH_WINDOW_MS    500.0f

/* 单发触发时调用一?robot_cmd.c 的拨轮上升沿)
 * [1230] ShootLatencyKickFrom(age_ms): 触发是"过了 age_ms 之前"发生的 → lat_t0 往回退 age_ms.
 *   视觉单发: RobotCMDTask(200Hz) 才看到 mode==2, 而 SP 帧是之前某一刻到的 (dbg_vision_frame_age_ms, 0~5ms)
 *   → 用帧到达时刻当 t0, 去掉这 0~5ms 的轮询量化抖动. 其它触发源 age_ms=0 (=ShootLatencyKick). */
void ShootLatencyKickFrom(float age_ms)
{
    int i;
    lat_t0       = DWT_GetTimeline_ms() - age_ms;
    /* [1230] 不再把 dbg_lat_ms 清成 -1: 上一发的测量值一直保持, 直到下一发量到新值才更新 → VarScope 上呈"台阶",
     *   而不是每发一开始就掉回 -1 的锯齿. 本发还在测量中(还没出结果)时用 dbg_lat_armed=1 / dbg_lat_n==0 区分:
     *   armed=1 且 n=0 = 新一发还没测到, 此时 dbg_lat_ms 仍是上一发的值; n>=1 = 本发已出结果(已更新).
     *   (上电后还没测到过时仍为初始值 -1) */
    dbg_lat_drop = 0.0f;
    dbg_lat_drop_l = 0.0f;
    dbg_lat_drop_r = 0.0f;
    dbg_lat_n    = 0;
    dbg_lat_last = -1.0f;
    dbg_lat_dial_speed = 0.0f;
    dbg_lat_dial_angle = 0.0f;
    dbg_lat_dial_angle0 = shoot_feedback_data.loader_angle; /* 触发时刻的拨盘累计角(算行程用) */
    last_hit_ms  = -1.0e9f;   /* 清掉不应期,保证本发第一次过弹一定能被记到 */
    lat_armed    = 1;
    lat_last_evt_t = 0.0f;        /* [1230] 观察窗基准: 还没过弹 → 窗从触发时刻起算 */
    lat_prev_evt_abs = lat_t0;    /* [1230] 第 1 发的 gap 基准 = 触发时刻 */

    /* [诊断] 窗口内统计初值: 最小转速=当前值, 最大落差=0 */
    dbg_lat_armed  = 1;
    dbg_lat_sl_min = fabsf(friction_l->measure.speed_aps);
    dbg_lat_sr_min = fabsf(friction_r->measure.speed_aps);
    dbg_lat_dl_max = 0.0f;
    dbg_lat_dr_max = 0.0f;

    /* 后仰幅度:以触发瞬间的 Pitch 为基?*/
    if (imu_att == 0)
        imu_att = INS_GetAttitudePtr();  /* INS_Init 之后一定有?*/
    if (imu_att)
        pitch_p0 = imu_att->Pitch;
    dbg_pitch_delta   = 0.0f;
    dbg_pitch_peak_ms = -1.0f;

    /* [改] 用当前值填满 10ms 滑窗, 避免第一拍出现假的大落差; 同时清零事件状态 */
    for (i = 0; i < LAT_BASE_N; i++)
    {
        lat_win_l[i] = fabsf(friction_l->measure.speed_aps);
        lat_win_r[i] = fabsf(friction_r->measure.speed_aps);
    }
    lat_win_i    = 0;
    lat_pend_cnt = 0;
    lat_pend_t0  = 0.0f;
    lat_evt_max  = 0.0f;
    lat_evt_max_l = 0.0f;
    lat_evt_max_r = 0.0f;
    lat_run_ok   = 0;
    lat_quiet_ok = 0;   /* [1231] 假过弹门控: Kick 后重新等"安静" */
    lat_quiet_cnt = 0;
}

/* 兼容旧调用: age_ms=0 (遥控拨轮/键鼠左键的触发就是本拍) */
void ShootLatencyKick(void)
{
    ShootLatencyKickFrom(0.0f);
}

/* 1kHz 调用(robot_task.h 的电机任务循? */
void ShootLatencyDetect(void)
{
    float sl = fabsf(friction_l->measure.speed_aps);
    float sr = fabsf(friction_r->measure.speed_aps);
    float bl = 0.0f, br = 0.0f;
    float dl, dr, t_ms;
    uint8_t i;
    /* [1230] 当前档位下的"摩擦轮在转"门槛: 目标转速的 70% (30档≈19600 / 18档≈14000 / 15档≈3500) */
    const float lat_min_speed = friction_target_speed_abs * LAT_MIN_SPEED_FRAC;

    /* --- 后仰幅度:Pitch 是连续量,不管有没有在观察都刷新,方便直接看波形 --- */
    if (imu_att)
    {
        dbg_pitch_now = imu_att->Pitch;
        /* 只在触发后的 PITCH_WINDOW_MS(500ms) 内统计后仰峰值:
         * 窗口再长就会把操作手自己移动云台的动作当成后坐(实测 Pitch 可从 2.5 变到 11)。 */
        if (lat_armed && (DWT_GetTimeline_ms() - lat_t0) <= PITCH_WINDOW_MS)
        {
            /* 取偏离基准的最大绝对值(后仰/前倾都算,看幅度) */
            float d = fabsf(imu_att->Pitch - pitch_p0);
            if (d > dbg_pitch_delta)
            {
                dbg_pitch_delta   = d;
                dbg_pitch_peak_ms = DWT_GetTimeline_ms() - lat_t0;
            }
        }
    }

    /* [改] 基线 = 最近 LAT_BASE_N(10) 个 1kHz 拍的最大值 —— 峰保滑窗.
     * 必须在把本拍写进窗口【之前】算完, 否则刚跌下去的这一拍会把基线自己也拉低. */
    for (i = 0; i < LAT_BASE_N; i++)
    {
        if (lat_win_l[i] > bl) bl = lat_win_l[i];
        if (lat_win_r[i] > br) br = lat_win_r[i];
    }

    if (!lat_armed)
    {
        dbg_lat_armed = 0;
        lat_win_l[lat_win_i] = sl;
        lat_win_r[lat_win_i] = sr;
        lat_win_i = (uint8_t)((lat_win_i + 1) % LAT_BASE_N);
        return;
    }

    dl = bl - sl;
    dr = br - sr;
    t_ms = DWT_GetTimeline_ms() - lat_t0;

    /* [诊断] 窗口内: 不管够不够阈值都记 —— 最小转速 / 最大落差 */
    if (sl < dbg_lat_sl_min) dbg_lat_sl_min = sl;
    if (sr < dbg_lat_sr_min) dbg_lat_sr_min = sr;
    if (dl > dbg_lat_dl_max) dbg_lat_dl_max = dl;
    if (dr > dbg_lat_dr_max) dbg_lat_dr_max = dr;

    /* [1231] 假过弹门控: Kick 之后先等摩擦轮回到平稳 (dl 连续 3 拍 < 300) 才认过弹.
     *   数据(ppppp): 10 条里 4 条是"拨盘还没动就判到过弹"(18/67/89/106 ms 的小值),
     *   那是上一发的余波/轮速抖动, 不是新弹. */
    if (!lat_quiet_ok)
    {
        if (dl < 300.0f && dr < 300.0f)
        {
            if (lat_quiet_cnt < 255) lat_quiet_cnt++;
            if (lat_quiet_cnt >= 3U) lat_quiet_ok = 1;
        }
        else
        {
            lat_quiet_cnt = 0;
        }
    }

    /* [新增] 急停档不检测: 峰保基线对"正常降速"同样敏感, 若此时摩擦轮被关掉,
     * 40000 -> 0 的过程会被当成一次过弹. 急停时本来就该没有过弹. */
    if (shoot_cmd_recv.shoot_mode == SHOOT_OFF)
    {
        lat_pend_cnt = 0;
        lat_run_ok   = 0;
    }
    else if (lat_quiet_ok && sl > lat_min_speed && sr > lat_min_speed && dl > LAT_DROP_TH && dr > LAT_DROP_TH)
    {
        /* 本段(连续满足)的起点. [改] 记起点而不是确认点, 否则每发白白多算 1ms */
        if (lat_pend_cnt == 0)
        {
            lat_pend_t0 = t_ms;
            lat_evt_max_l = dl;
            lat_evt_max_r = dr;
            lat_evt_max  = (dl > dr) ? dl : dr;
            lat_run_ok   = 0;
        }
        else
        {
            if (dl > lat_evt_max_l) lat_evt_max_l = dl;
            if (dr > lat_evt_max_r) lat_evt_max_r = dr;
            if (dl > lat_evt_max) lat_evt_max = dl;
            if (dr > lat_evt_max) lat_evt_max = dr;
        }

        if (lat_pend_cnt < 255) lat_pend_cnt++;   /* [修复] 饱和不再回绕到 0 重触发 */

        /* [改] 连续 LAT_CONFIRM_TICKS 拍都成立才算真过弹: 单拍毛刺会被下一拍否掉 */
        if (lat_pend_cnt == LAT_CONFIRM_TICKS)
        {
            /* 不应期去抖:一颗球穿过摩擦轮会让轮速出现多次瞬态,50ms 内只算一次 */
            if (lat_pend_t0 - last_hit_ms >= LAT_REFRACTORY_MS || dbg_lat_n == 0)
            {
                if (dbg_lat_n == 0) /* 只记第一次的时刻: 触发→第1发 */
                    dbg_lat_ms = lat_pend_t0;
                /* [1230] 每发间隔: 上一次过弹(或触发)→本次过弹; 每过一发都刷新 → 连续开火也能每发有数 */
                {
                    float evt_abs = lat_t0 + lat_pend_t0;
                    dbg_lat_gap_ms = evt_abs - lat_prev_evt_abs;
                    lat_prev_evt_abs = evt_abs;
                }
                lat_last_evt_t = lat_pend_t0; /* [1230] 观察窗从最近一次过弹续 1.5s */
                if (dbg_lat_n < 255) dbg_lat_n++; /* [1230] 饱和不回绕 (连续开火会数到很多发) */
                dbg_lat_last = lat_pend_t0;
                lat_run_ok   = 1;
            }
            last_hit_ms = lat_pend_t0;
        }

        /* 第一发事件期间持续把 ch7 刷成峰值跌幅(确认那一刻才刚过 1000 阈值) */
        if (lat_run_ok && dbg_lat_n == 1)
        {
            dbg_lat_drop = lat_evt_max;
            dbg_lat_drop_l = lat_evt_max_l;
            dbg_lat_drop_r = lat_evt_max_r;
            dbg_lat_dial_speed = shoot_feedback_data.loader_speed; /* 过弹瞬间的拨盘转速 */
            dbg_lat_dial_angle = shoot_feedback_data.loader_angle;
        }
    }
    else
    {
        lat_pend_cnt = 0;   /* 回落后重新起算, 下一段要重新确认 */
        lat_run_ok   = 0;
    }

    lat_win_l[lat_win_i] = sl;
    lat_win_r[lat_win_i] = sr;
    lat_win_i = (uint8_t)((lat_win_i + 1) % LAT_BASE_N);

    /* [1230] 观察窗: 从"触发或最近一次过弹"起再等 1.5s → 连续开火时窗一直续着, 打多少发测多少发 */
    if (t_ms - lat_last_evt_t > LAT_WINDOW_MS)
    {
        lat_armed = 0;
        dbg_lat_armed = 0;
    }
}

/* ==================== [修复] 停止后残留积分导致松手反向加?==================== */
/* 现象:打完弹松开拨轮(拨轮?)?摩擦轮会【反向加速】再慢慢停下.
 * 根因:dji_motor.c ?DJIMotorStop() 只置 stop_flag、【不?PID 状态?
 *          void DJIMotorStop(DJIMotor *motor) { motor->stop_flag = MOTOR_STOP; }
 *       ?DJIMotorControl() 在停止期间【仍然照常算 PID?只在最后把发送报文清?.
 *       于是 FRICTION_OFF 期间速度环误差恒?(0 - 40000) = -40000,
 *       积分项一路累积到 -IntegralLimit(-10000) 并锁在那?
 *       等电机被【重新使能】时,那个 -10000 立刻变成大电流指?-> 反向加?
 *       轮子倒转后误差反向、积分项慢慢泄放 -> 反向转速逐渐减小 -> "慢慢停下".
 * 修法:记录"上一次是停止状?,在【重新使能的那一拍】先把两?PID 的状态清?
 *       再放开电机.这样重新使能时是干净?PID,不会有残留冲?
 * 注意:这里只清 PID,不改任何 PID 参数,也不改电机模? */
static uint8_t friction_was_stopped = 0; // 1=上一拍处于停止状?
void ShootInit()
{
    /* [新增] 取一?IMU 姿态指??1kHz 的后仰幅度测量使?
     * 必须在这里取(INS_Init 已在 GimbalInit 里调用过),否则第一个单发之?     * ch14 ?Pitch 会一直是 0. */
    imu_att = INS_GetAttitudePtr();

    // 左摩擦轮
    Motor_Init_Config_s friction_config = {
        .can_init_config = {
            .can_handle = &hcan2,
        },
        .controller_param_init_config = {
            .speed_PID = {
                .Kp = 8, // 8 -> 16 (调硬: 过弹掉速更浅/恢复更快)
                .Ki = 0.5, // 0.5 -> 1.0
                .Kd = 0,
                .Improve = PID_Integral_Limit,
                .IntegralLimit = 10000,
                .MaxOut = 16384, // 15000 -> 16384 (C620 电流命令满量程)
            },
            .current_PID = {
                .Kp = 0.7, // 0.7 -> 1.5 (调硬: 过弹瞬间实际电流只到 ~7000, 有空间)
                .Ki = 0.1, // 0.1 -> 0.2
                .Kd = 0,
                .Improve = PID_Integral_Limit,
                .IntegralLimit = 10000,
                .MaxOut = 16384, // 15000 -> 16384
            },
        },
        .controller_setting_init_config = {
            .angle_feedback_source = MOTOR_FEED,
            .speed_feedback_source = MOTOR_FEED,

            .outer_loop_type = SPEED_LOOP,
            .close_loop_type = SPEED_LOOP | CURRENT_LOOP,
            .motor_reverse_flag = MOTOR_DIRECTION_NORMAL,
        },
        .motor_type = M3508};
    /* [改 2026-12-25] 实际接线: 左摩擦轮 = CAN tx_id 2, 右摩擦轮 = tx_id 1 (之前变量名接反了).
     * 只交换变量名: 每个 tx_id 对应的方向标志不变 (tx1=NORMAL, tx2=REVERSE). */
    friction_config.can_init_config.tx_id = 2;  // 左摩擦轮 (tx_id 2 -> 反馈 0x202)
    friction_config.controller_setting_init_config.motor_reverse_flag = MOTOR_DIRECTION_REVERSE;
    friction_l = DJIMotorInit(&friction_config);

    friction_config.can_init_config.tx_id = 1;  // 右摩擦轮 (tx_id 1 -> 反馈 0x201)
    friction_config.controller_setting_init_config.motor_reverse_flag = MOTOR_DIRECTION_NORMAL;
    friction_r = DJIMotorInit(&friction_config);

    // 两个 M2006 (CH7 拨杆拨下时转)
    Motor_Init_Config_s m2006_config = {
        .can_init_config = {
            .can_handle = &hcan2,
        },
        .controller_param_init_config = {
            .speed_PID = {
                .Kp = 20, .Ki = 1, .Kd = 0,
                .Improve = PID_Integral_Limit,
                .IntegralLimit = 10000,
                .MaxOut = 15000,
            },
            .current_PID = {
                .Kp = 0.7, .Ki = 0.1, .Kd = 0,
                .Improve = PID_Integral_Limit,
                .IntegralLimit = 10000,
                .MaxOut = 15000,
            },
        },
        .controller_setting_init_config = {
            .angle_feedback_source = MOTOR_FEED,
            .speed_feedback_source = MOTOR_FEED,
            .outer_loop_type = SPEED_LOOP,
            .close_loop_type = SPEED_LOOP | CURRENT_LOOP,
            .motor_reverse_flag = MOTOR_DIRECTION_NORMAL,
        },
        .motor_type = M2006};
    m2006_config.can_init_config.tx_id = 3;
    m2006_l = DJIMotorInit(&m2006_config);
    m2006_config.can_init_config.tx_id = 4;
    m2006_r = DJIMotorInit(&m2006_config);

        CANComm_Init_Config_s shoot_comm_conf = {
        .can_config = {
            .can_handle = &hcan1,
            /* [1228] 0x314 → 0x103: 板间控制报文改到 0x100~0x10x (ID 小于 0x200 的电机帧)
             * → CAN 仲裁时板间控制报文优先, 不会被 4 个 M3508 的 1kHz 反馈挤掉 (需底盘板同步改) */
            .tx_id = 0x103,
            .rx_id = 0x313,
        },
        .recv_data_len = sizeof(Shoot_Upload_Data_s),
        .send_data_len = sizeof(Shoot_Ctrl_Cmd_s),
        /* [改] 10 -> 30: 底盘的上传改成 100Hz 节流了(见底盘 shoot.c 的 ShootUploadMaybe),
         * daemon_count=10 时容错只有 10×10ms = 100ms, CAN1 上电机反馈一挤就可能
         * 连续丢 100ms 而误判"底盘离线", 导致云台一直用旧值(又是波形冻住).
         * 放到 30 后容错 300ms, 足够扛住偶发丢帧. */
        .daemon_count = 30,
    };
    shoot_can_comm = CANCommInit(&shoot_comm_conf);


    

    shoot_pub = PubRegister("shoot_feed", sizeof(Shoot_Upload_Data_s));
    shoot_sub = SubRegister("shoot_cmd", sizeof(Shoot_Ctrl_Cmd_s));
}

/* 机器人发射机构控制核心任?*/
void ShootTask()
{
    // 从cmd获取控制数据
    SubGetMessage(shoot_sub, &shoot_cmd_recv);

    /* ---------- [移植] 刷新监测变量(放在模式分派之前,任何模式下都更新) ---------- */
    friction_l_speed_abs = fabsf(friction_l->measure.speed_aps); // 左轮取绝对值
    friction_r_speed_abs = fabsf(friction_r->measure.speed_aps); // 右轮取绝对值
    friction_speed_diff = friction_l_speed_abs - friction_r_speed_abs; // 左减右
    friction_l_speed_raw = friction_l->measure.speed_aps;       // 带符号,判断转向
    friction_r_speed_raw = friction_r->measure.speed_aps;
    friction_l_current = (float)friction_l->measure.real_current; // 诊断反馈?恒为0说明反馈丢了
    friction_r_current = (float)friction_r->measure.real_current;
    friction_l_temp = (float)friction_l->measure.temperature;   // 判断是否堵转发热
    friction_r_temp = (float)friction_r->measure.temperature;
    m2006_l_speed_aps = m2006_l->measure.speed_aps;             /* 2006 左轮转速, °/s (带符号) */
    m2006_r_speed_aps = m2006_r->measure.speed_aps;             /* 2006 右轮转速, °/s (带符号) */
    m2006_speed_diff = m2006_l_speed_aps - m2006_r_speed_aps;   /* 转速差 = 左 - 右 */

    /* ---------- [诊断] 标量自证:不经过任何数?直接累加/取极?---------- */
    dbg_calls++;
    dbg_l_last = friction_l_speed_abs;
    dbg_t_last = DWT_GetTimeline_ms();
    if (friction_l_speed_abs > dbg_l_max) dbg_l_max = friction_l_speed_abs;
    if (friction_r_speed_abs > dbg_r_max) dbg_r_max = friction_r_speed_abs;
    if (fabsf(friction_speed_diff) > dbg_diff_max) dbg_diff_max = fabsf(friction_speed_diff);
    {
        float fl = fabsf(friction_l->measure.speed_aps); // 直接从电机反馈结构体?绕过中间变量
        float fr = fabsf(friction_r->measure.speed_aps);
        if (fl > dbg_fb_l_max) dbg_fb_l_max = fl;
        if (fr > dbg_fb_r_max) dbg_fb_r_max = fr;
    }

    //对shoot mode等于SHOOT_STOP的情况特殊处?直接停止所有电?紧急停?
    if (shoot_cmd_recv.shoot_mode == SHOOT_OFF)
    {
        DJIMotorStop(friction_l);
        DJIMotorStop(friction_r);

        friction_was_stopped = 1; // [修复] 记住"已经停过"

        /* [修复] 停止期间【每一拍都?PID 状态?让积分项永远没机会累?
         * 原因:DJIMotorStop() 只置标志、不?PID,?DJIMotorControl() 在停止时
         * 仍照常算 PID. 于是误差恒为 (0-40000) 会让积分项一路上冲到 -10000 并锁?
         * 一旦重新使?那个 -10000 立刻变成大电流指?-> 摩擦轮【反向加速?
         * 之后再靠误差反向慢慢泄放 -> 表现?反向加速后慢慢停下".
         * 每拍清零?停止期间 PID 输出始终干净,重新使能时不会带残留冲击. */
        friction_l->motor_controller.speed_PID.ITerm = 0;
        friction_l->motor_controller.speed_PID.Last_ITerm = 0;
        friction_l->motor_controller.speed_PID.Iout = 0;
        friction_l->motor_controller.speed_PID.Output = 0;
        friction_l->motor_controller.speed_PID.Last_Output = 0;
        friction_l->motor_controller.current_PID.ITerm = 0;
        friction_l->motor_controller.current_PID.Last_ITerm = 0;
        friction_l->motor_controller.current_PID.Iout = 0;
        friction_l->motor_controller.current_PID.Output = 0;
        friction_l->motor_controller.current_PID.Last_Output = 0;

        friction_r->motor_controller.speed_PID.ITerm = 0;
        friction_r->motor_controller.speed_PID.Last_ITerm = 0;
        friction_r->motor_controller.speed_PID.Iout = 0;
        friction_r->motor_controller.speed_PID.Output = 0;
        friction_r->motor_controller.speed_PID.Last_Output = 0;
        friction_r->motor_controller.current_PID.ITerm = 0;
        friction_r->motor_controller.current_PID.Last_ITerm = 0;
        friction_r->motor_controller.current_PID.Iout = 0;
        friction_r->motor_controller.current_PID.Output = 0;
        friction_r->motor_controller.current_PID.Last_Output = 0;
    }
    else // 恢复运行
    {
        DJIMotorEnable(friction_l);
        DJIMotorEnable(friction_r);
        friction_was_stopped = 0;
    }

    // 如果上一次触发单发或3发指令的时间加上不应期仍然大于当前时?尚未休眠完毕),直接返回即可
    // 单发模式主要提供给能量机关激活使?以及英雄的射击大部分处于单发)
   


    /* [1228] 0x103 是 4 个分片(29B) @200Hz = 800 帧/s, 占 CAN1 太多 → 100Hz (隔一拍发)
     * [1230] 但【指令一变就立刻发】(load_mode/shoot_mode/friction/bullet_speed/shoot_rate/lid_mode):
     *   单发的 LOAD_1_BULLET 上升沿原来还要在 100Hz 的"隔一拍"里等 0~5ms → 延迟抖动;
     *   变化即发把这层去掉 (稳态仍 100Hz, 只在变化的当拍多补一帧). */
    {
        static Shoot_Ctrl_Cmd_s shoot_tx_last;
        static uint8_t shoot_tx_inited = 0;
        static uint8_t shoot_tx_div;
        uint8_t tx_changed = (shoot_tx_inited == 0) ||
                             (shoot_tx_last.load_mode != shoot_cmd_recv.load_mode) ||
                             (shoot_tx_last.shoot_mode != shoot_cmd_recv.shoot_mode) ||
                             (shoot_tx_last.friction_mode != shoot_cmd_recv.friction_mode) ||
                             (shoot_tx_last.bullet_speed != shoot_cmd_recv.bullet_speed) ||
                             (shoot_tx_last.shoot_rate != shoot_cmd_recv.shoot_rate) ||
                             (shoot_tx_last.lid_mode != shoot_cmd_recv.lid_mode);
        if (tx_changed || ++shoot_tx_div >= 2)
        {
            shoot_tx_div = 0;
            shoot_tx_last = shoot_cmd_recv;
            shoot_tx_inited = 1;
            CANCommSend(shoot_can_comm, (uint8_t *)&shoot_cmd_recv);
        }
    }

   


    // // 确定是否开启摩擦轮,后续可能修改为键鼠模式下始终开启摩擦轮(上场时建议一直开?
    if (shoot_cmd_recv.friction_mode == FRICTION_ON)
    {
        // ---- ?先确定目标转?----
        switch (shoot_cmd_recv.bullet_speed)
        {
        case SMALL_AMU_15:
            friction_target_speed_abs = FRICTION_SPEED_REF_15;
            break;
        case SMALL_AMU_18:
            friction_target_speed_abs = FRICTION_SPEED_REF_18;
            break;
        case SMALL_AMU_30:
            friction_target_speed_abs = FRICTION_SPEED_REF_30;
            break;
        default: // 遥控器模式下 bullet_speed 恒为初?0,会落到这?跟随 30 ?日常射弹速度)
            friction_target_speed_abs = FRICTION_SPEED_REF_30;
            break;
        }

        // ---- ?直接下发目标转?前馈已移?速度环为?PI) ----
        DJIMotorSetRef(friction_l, friction_target_speed_abs + FRICTION_LEFT_BIAS); // 左轮偏置: 补过弹时左轮多掉的那截
        DJIMotorSetRef(friction_r, friction_target_speed_abs);
    }
    else // 关闭摩擦轮
    {
        /* [修复] 缓停:不用速度环急刹,改为停用电机输出,让轮子纯机械惰行.
         *
         * 原做?DJIMotorSetRef(...,0) 让速度环主动把 40000 刹到 0,停得很快.
         * 现改?DJIMotorStop(): dji_motor.c 里有
         *     if (motor->stop_flag == MOTOR_STOP)
         *         memset(sender_assignment[group].tx_buff + 2*num, 0, sizeof(uint16_t));
         * 会把该电机的 CAN 电流指令置零 -> 三相桥高?-> 不驱动也不制?
         * 轮子只靠减速箱/轴承摩擦和风阻减?表现为约 0.5~1s 的指数衰减缓?
         *
         * 必须同时?PID 状?否则重新使能时积分残留会造成冲击(反向加?. */
        friction_target_speed_abs = 0;
        DJIMotorSetRef(friction_l, 0);
        DJIMotorSetRef(friction_r, 0);
        DJIMotorStop(friction_l);
        DJIMotorStop(friction_r);

        // ---- 左轮 PID 状态清?----
        friction_l->motor_controller.speed_PID.ITerm         = 0;
        friction_l->motor_controller.speed_PID.Last_ITerm    = 0;
        friction_l->motor_controller.speed_PID.Iout          = 0;
        friction_l->motor_controller.speed_PID.Output        = 0;
        friction_l->motor_controller.speed_PID.Last_Output   = 0;
        friction_l->motor_controller.current_PID.ITerm       = 0;
        friction_l->motor_controller.current_PID.Last_ITerm  = 0;
        friction_l->motor_controller.current_PID.Iout        = 0;
        friction_l->motor_controller.current_PID.Output      = 0;
        friction_l->motor_controller.current_PID.Last_Output = 0;

        // ---- 右轮 PID 状态清?----
        friction_r->motor_controller.speed_PID.ITerm         = 0;
        friction_r->motor_controller.speed_PID.Last_ITerm    = 0;
        friction_r->motor_controller.speed_PID.Iout          = 0;
        friction_r->motor_controller.speed_PID.Output        = 0;
        friction_r->motor_controller.speed_PID.Last_Output   = 0;
        friction_r->motor_controller.current_PID.ITerm       = 0;
        friction_r->motor_controller.current_PID.Last_ITerm  = 0;
        friction_r->motor_controller.current_PID.Iout        = 0;
        friction_r->motor_controller.current_PID.Output      = 0;
        friction_r->motor_controller.current_PID.Last_Output = 0;
    }

    // 开关弹舱盖
    if (shoot_cmd_recv.lid_mode == LID_CLOSE)
    {
        //...
    }
    else if (shoot_cmd_recv.lid_mode == LID_OPEN)
    {
        //...
    }

    comm_shoot_online = CANCommIsOnline(shoot_can_comm);
    if (comm_shoot_online)
   {
    shoot_feedback_data = *(Shoot_Upload_Data_s *)CANCommGet(shoot_can_comm);
   }
    /* 拨盘遥测 (VarScope 直读): 0x313 回传的拨盘角度/转速 */
    dbg_loader_angle = shoot_feedback_data.loader_angle;
    dbg_loader_speed = shoot_feedback_data.loader_speed;
    /* [1231] 底盘拨盘状态镜像 (0x313 新增字段) */
    dbg_dial_load_mode = shoot_feedback_data.dial_load_mode;
    dbg_dial_zero_state = shoot_feedback_data.dial_zero_state;
    dbg_dial_zero_cnt = shoot_feedback_data.dial_zero_cnt;
    dbg_dial_fault_cnt = shoot_feedback_data.dial_fault_cnt;
    dbg_dial_fault_reason = shoot_feedback_data.dial_fault_reason;
    dbg_dial_dm_state = shoot_feedback_data.dial_dm_state;
    dbg_dial_stall_cnt = shoot_feedback_data.dial_stall_cnt;
    dbg_dial_speed_target_dps = (float)shoot_feedback_data.dial_speed_target_dps;

    // 反馈数据,目前暂时没有要设定的反馈数据,后续可能增加应用离线监测以及卡弹反馈
    PubPushMessage(shoot_pub, (void *)&shoot_feedback_data);
    friction_l_speed = friction_l->measure.speed_aps;


    /* [临时] SwB(CH8) 下档 -> 只让左 2006 正转(10000), 右轮停 */
    if (switch_is_down(rc_switch_right))
    {
        DJIMotorEnable(m2006_l);
        DJIMotorSetRef(m2006_l, 10000.0f);
        DJIMotorSetRef(m2006_r, 0.0f);
        DJIMotorStop(m2006_r);
    }
    else
    {
        /* [临时] SwD(CH10) 下档 -> 反转; SwA(CH7) 下档 -> 正转; 否则停 */
        float base_ref = 0.0f;
        /* [1231] 自瞄档(左开关[中])里 SwD(CH10) 改作"拨盘预转 170°" → 不再驱动 2006 反转;
         *   SwA(CH7) 的 2006 正转照旧. 其它档位 SwD 还是 2006 反转. */
        if (switch_is_down(rc_switch_spin) && !switch_is_mid(rc_switch_left))
            base_ref = -20000.0f;
        else if (switch_is_down(rc_switch_7))
            base_ref = 20000.0f;

        if (base_ref != 0.0f)
        {
            /* 差速前馈: 实测转速差(左-右) -> 快的一边减、慢的一边加, 让两边转速靠拢 */
            float trim = 0.2f * m2006_speed_diff;
            if (trim > 3000.0f)
                trim = 3000.0f;
            else if (trim < -3000.0f)
                trim = -3000.0f;

            DJIMotorEnable(m2006_l);
            DJIMotorEnable(m2006_r);
            DJIMotorSetRef(m2006_l, base_ref - trim);
            DJIMotorSetRef(m2006_r, base_ref + trim);
        }
        else
        {
            DJIMotorSetRef(m2006_l, 0);
            DJIMotorSetRef(m2006_r, 0);
            DJIMotorStop(m2006_l);
            DJIMotorStop(m2006_r);
        }
    }

    RttSend();

}
