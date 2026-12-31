# 上下位机通信协议（SP 协议）

> 云台板（下位机）↔ 视觉上位机，走 **USB 虚拟串口（USB VCP / CDC）**。
> 本文按 **2026-12-27 核对/修正后**的代码整理，与 `sp_protocol.c/.h`、`robot_cmd.c` 里的实现一致。
> 旧的 `master_process` / seasky 协议（[湖南大学RoboMaster电控组通信协议.md](湖南大学RoboMaster电控组通信协议.md)）已停用。

---

## 1. 链路

| 项 | 说明 |
|---|---|
| 物理层 | 云台板 MicroUSB → 上位机 USB 的 **CDC 虚拟串口**（无波特率） |
| USB | Full Speed，单包 ≤ 64 B；一帧 29 B / 43 B，一帧一包即可 |
| 下位机 → 上位机 | **1 kHz**（INS 任务 `StartINSTASK` 里 `SPProtocolSend()`，`osDelay(1)`）→ 约 43 kB/s |
| 上位机 → 下位机 | 由视觉端决定发送频率（可看 `sp_rx_freq_hz` / `sp_rx_dt_ms`） |
| 在线判定 | 距上一帧**有效帧** > 25 ms 判离线（Daemon reload_count=5 × 5 ms） |
| 收帧方式 | USB 中断里逐字节状态机：找 `'S','P'` 帧头 → 凑满固定长度 → CRC 校验；**支持拆包/粘包** |
| 旧协议 | `VISION_USE_VCP` 已注释掉（`gimbal/application/robot_def.h`），USB VCP 由 SP 协议独占 |

---

## 2. 帧格式

- 全部 **小端**、`#pragma pack(1)` 无填充；float 为 IEEE-754 单精度。
- 帧头 2 字节：`'S'`(0x53) `'P'`(0x50)。
- 末尾 **CRC16**：
  - **CRC16/MODBUS**（表驱动，初值 `0xFFFF`，`crc = (crc >> 8) ^ table[(crc ^ byte) & 0xFF]`）；
  - 计算范围 = **除 `crc16` 字段外的全部字节**（`len - 2`）；
  - `crc16` **小端存放**（低字节在前）。
- 校验失败：该帧丢弃，`sp_rx_crc_err_cnt++`，状态机继续找下一个 `'S','P'`。

---

## 3. 下位机 → 上位机（云台 → 视觉）：43 B，1 kHz

```c
typedef struct {
    uint8_t  head[2];      // 'S','P'
    uint8_t  mode;         // 0 空闲 1 自瞄 2 小符 3 大符 (目前只发 0/1)
    float    q[4];         // 四元数 w,x,y,z (绝对姿态 INS.q)
    float    yaw;          // rad, 上电为 0 的绝对 yaw, ±180
    float    yaw_vel;      // rad/s
    float    pitch;        // rad, 重力绝对零位, 向上为正
    float    pitch_vel;    // rad/s, 向上为正
    float    bullet_speed; // m/s
    uint16_t bullet_count; // 累计发弹数 (目前恒 0)
    uint16_t crc16;        // 小端
} SP_GimbalToVision_t;
```

| 偏移 | 大小 | 类型 | 字段 | 说明 |
|---:|---:|---|---|---|
| 0 | 2 | u8[2] | head | `'S' 'P'` |
| 2 | 1 | u8 | mode | 0 空闲；1 自瞄（左开关[中]）；2/3 预留（小符/大符） |
| 3 | 16 | f32[4] | q | **w, x, y, z** —— `INS.q` 绝对姿态（上电 yaw=0，pitch/roll 由重力对齐） |
| 19 | 4 | f32 | yaw | rad；`INS.Yaw`（上电为 0 的绝对航向角，±180） |
| 23 | 4 | f32 | yaw_vel | rad/s；`INS.Gyro[2]` |
| 27 | 4 | f32 | pitch | rad；`INS.Pitch`（**重力绝对零位、向上为正**） |
| 31 | 4 | f32 | pitch_vel | rad/s；`INS.Gyro[0]`（向上为正） |
| 35 | 4 | f32 | bullet_speed | m/s；有裁判系统实测弹速（>0.5）用实测，否则占位 **15.0** |
| 39 | 2 | u16 | bullet_count | 累计发弹数（目前恒 **0**） |
| 41 | 2 | u16 | crc16 | CRC16/MODBUS，小端 |

> 符号：`SP_FB_YAW_SIGN=+1`、`SP_FB_PITCH_SIGN=+1`、`SP_FB_PITCH_VEL_SIGN=+1`
> → 上报的 yaw/pitch/角速度**就是 INS 的原始值**，没有取反。
> `SP_FB_QUAT_PITCH_FLIP=0` → q 原样（w,x,y,z）。

---

## 4. 上位机 → 下位机（视觉 → 云台）：29 B

```c
typedef struct {
    uint8_t  head[2];   // 'S','P'
    uint8_t  mode;      // 0 不控制 1 控制云台不开火 2 控制云台且开火
    float    yaw;       // rad, 绝对目标角 (上电零位, ±180)
    float    yaw_vel;   // rad/s
    float    yaw_acc;   // rad/s^2
    float    pitch;     // rad, 绝对目标角 (重力零位, 向上为正)
    float    pitch_vel; // rad/s
    float    pitch_acc; // rad/s^2
    uint16_t crc16;     // 小端
} SP_VisionToGimbal_t;
```

| 偏移 | 大小 | 类型 | 字段 | 说明 |
|---:|---:|---|---|---|
| 0 | 2 | u8[2] | head | `'S' 'P'` |
| 2 | 1 | u8 | mode | 0 不控制 / 1 控制云台不开火 / 2 控制云台且开火 |
| 3 | 4 | f32 | yaw | rad —— **绝对目标角**（上电为 0，±180） |
| 7 | 4 | f32 | yaw_vel | rad/s（前馈） |
| 11 | 4 | f32 | yaw_acc | rad/s²（前馈） |
| 15 | 4 | f32 | pitch | rad —— **绝对目标角**（重力零位，向上为正） |
| 19 | 4 | f32 | pitch_vel | rad/s（前馈） |
| 23 | 4 | f32 | pitch_acc | rad/s²（前馈） |
| 27 | 2 | u16 | crc16 | CRC16/MODBUS，小端 |

---

## 5. 语义 / 符号约定

### 5.1 yaw

- **上电 yaw = 0**（`InitQuaternion` 强制 yaw 置 0），之后是**绝对角**，范围 **(−180, 180]**（`atan2`）。
- **符号统一**：`SP_FB_YAW_SIGN = +1`（上报不取反）、`VISION_YAW_SIGN = +1`（视觉目标直接用）
  → 上位机 yaw 与下位机 `INS.Yaw` / `YawTotalAngle` 是**同一套坐标**（正方向相同）。
- **±180 过零处理（重要）**：
  - 下位机底盘 yaw 环的反馈是 `YawTotalAngle`（**累计角**，转过 180° 后可能 >180 或 <−180）；
  - 收到的 ±180 目标在底盘 `gimbal.c` 里先算**最短路径误差**：
    `err = wrap180(target − YawTotalAngle)`，目标等效为 `YawTotalAngle + err`；
  - → 在 ±180 附近，目标跨过 ±180 时只会转「短的那边」，不会绕 360° 的远路。
- 视觉 yaw 目标 → 云台板经 **CAN 0x350** `yaw_target_deg` 发到底盘板 yaw 位置环（`yaw_imu_deg` 为反馈）。
- `yaw_vel` / `yaw_acc`：`gimbal_cmd_send.yaw_vel / yaw_acc` 有赋值，但 **0x350 的 `Yaw_Ctrl_Cmd_s` 没有这两个字段 → 目前没到底盘，不生效**（后续要做需两板同步改结构体）。

### 5.2 pitch

- **零位**：IMU 重力对齐（水平 = 0）。
- **上位机 → 下位机发的 `pitch`（角度、角速度、角加速度）是「向上为正」**（2026-12-28 实测确认）。
  云台内部 IMU Pitch 域与它反号 → 在消费口取反：**`VISION_PITCH_SIGN = −1`**
  （`pitch` / `pitch_vel` / `pitch_acc` 三处都乘它，一起变号）。
  → 因此 `pitch_angle_target_deg`、`dbg_vision_pitch_cmd` 是**内部域**，和上位机原始值
  `dbg_vision_pitch` 反号；`pitch_angle_deg`（IMU Pitch）也是内部域。
- `LimitPitchTarget()` 软限幅 **−28° ~ +15°**（内部 IMU Pitch 度）。
- 云台板内部 pitch 控制是取负的（`pitch_measure = −IMU Pitch`、速度环反馈 `−Gyro[0]`）。
- `pitch_vel` / `pitch_acc`：**目前下位机没有消费**（`gimbal.c` 没读这两个字段）→ 不生效。
  （若以后要接：云台 pitch 速度环的给定域是 `−Gyro[0]`（负 = 抬头），
  「向上为正」的 `pitch_vel` 需要**取负**再叠到 `speed_ref` 上。）

### 5.3 模式与触发（云台板 `robot_cmd.c`）

| 左开关 | 函数 | 说明 |
|---|---|---|
| 上 | `MouseKeySet()` | 键鼠控制 |
| **中** | **`VisionAimSet()`** | **视觉自瞄（SP 协议生效）** |
| 下 | `RemoteControlSet()` | 遥控器 |

- 右开关：上 = 正常（`GIMBAL_GYRO_MODE` / `CHASSIS_NO_FOLLOW`），下 = 失能（`ZERO_FORCE`）。
- 上报的 `mode`（云台→视觉）：左开关[中] → 1（自瞄），否则 0。
- **自瞄档（左开关[中]）摩擦轮常开预热**：只要左开关在[中]，无论 `mode` 是几、视觉是否在线，
  `shoot_mode=SHOOT_ON`、`friction_mode=FRICTION_ON`、`bullet_speed=SMALL_AMU_30`（30 m/s 档）
  → 摩擦轮一进自瞄档就预转；上位机给开火准许（`mode==2`）时直接拨弹，不用等摩擦轮加速。
- 视觉→云台 `mode` 的消费（**发弹只听上位机 mode**：只有 `mode==2` 才拨弹，其余一律 `LOAD_STOP`）：
  - `mode == 0`：**不控制云台** → 云台保持上一帧目标（`gimbal_cmd_send` 不更新），前馈清零；
    **不拨弹**（`LOAD_STOP`，摩擦轮仍预热）；
  - `mode == 1`：控制云台 + **不拨弹**（`LOAD_STOP`，摩擦轮仍预热）；
  - `mode == 2`：控制云台 + **开火准许 → 直接拨弹**（`LOAD_BURSTFIRE`，射频 8 发/s，弹速档 `SMALL_AMU_30`，摩擦轮已预热）。
  - 旧行为（`mode==1` 时 `SHOOT_OFF`+`FRICTION_OFF` 全关 / `mode==0` 时保持上一拍射击状态）已废：自瞄档下发弹状态不再沿用上一模式（键鼠/遥控）残留。
- **掉线保护**（无有效帧 / 超过 25 ms / `SPProtocolGetRecv()==NULL`）：
  前馈清零、`LOAD_STOP` 停拨弹、**云台保持上一周期目标**、摩擦轮仍预热；视觉重连后自动恢复。
- 没有平滑/预测：每收到一帧就把 `yaw/pitch` 当目标（绝对角），由云台/底盘 PID 去追。

### 5.4 相关观测变量（VarScope）

| 变量 | 含义 |
|---|---|
| `sp_rx_frame_cnt` | 有效帧累计计数（不涨 = 断链） |
| `sp_rx_crc_err_cnt` | CRC 失败计数 |
| `sp_rx_freq_hz` / `sp_rx_dt_ms` / `sp_rx_dt_max_ms` | 实际接收频率 / 帧间隔 / 最大间隔 |
| `sp_rx_tick_ms` | 最近有效帧到达时刻（HAL tick） |
| `dbg_vision_mode` | 视觉帧 `mode`（−1 = 没收到过） |
| `dbg_vision_yaw_raw` | 视觉原始 `yaw`（rad） |
| `dbg_vision_yaw_cmd` | 下发给云台的 yaw 目标（度，已乘符号） |
| `dbg_vision_yaw_vel` / `dbg_vision_yaw_acc` | 视觉 yaw 前馈（deg/s、rad/s²） |
| `dbg_vision_pitch` / `dbg_vision_pitch_cmd` | 视觉原始 pitch（rad）/ 下发 pitch 目标（度） |
| `dbg_vision_pitch_vel` / `dbg_vision_pitch_acc` | 视觉 pitch 前馈（rad/s、rad/s²） |
| `dbg_vision_frame_age_ms` | 距上一帧有效帧的毫秒数 |
| `dbg_vision_rx_freq_hz` 等 | 上位机接收频率观测的桥接 |

---

## 6. 代码位置

| 文件 | 内容 |
|---|---|
| `gimbal/modules/master_machine/sp_protocol.c/.h` | 协议本体：帧定义、CRC16、收帧状态机、`SPProtocolSend/Init/SetMode/SetBullet/GetRecv/IsOnline` |
| `gimbal/application/cmd/robot_cmd.c` → `VisionAimSet()` | 视觉帧的消费：yaw/pitch 目标、前馈、开火/停火、掉线保护、符号宏 |
| `gimbal/application/robot_task.h` → `StartINSTASK` | `SPProtocolInit()`；1 kHz 循环里 `SPProtocolSend()` |
| `gimbal/bsp/usb/bsp_usb.c` | USB VCP 收发（`USBInit(rx_cbk)` / `USBTransmit`） |
| `gimbal/application/gimbal/gimbal.c` | 目标→ pitch 本地环；yaw 目标经 0x350 发底盘 |
| `chassis/application/gimbal/gimbal.c` | yaw 位置环（含 ±180 最短路径 wrap） |

---

## 7. 变更记录

### 2026-12-27 按上位机约定核对后的修改

| 项 | 之前 | 现在（与上位机约定一致） |
|---|---|---|
| 上报姿态 | `q_rel = q0⁻¹·q`（相对上电姿态）+ `rel_yaw` / `rel_pitch` | **绝对** `INS.q` / `INS.Yaw` / `INS.Pitch`（上电 yaw=0，pitch 重力绝对） |
| pitch 上报符号 | `SP_FB_PITCH_SIGN = −1`，且 q 的 x/y 取反 | `SP_FB_PITCH_SIGN = +1`，`SP_FB_QUAT_PITCH_FLIP = 0` → **向上为正** |
| 视觉 yaw 目标 | `VISION_YAW_SIGN = −1`（取反） | `VISION_YAW_SIGN = +1`（与上报同坐标，直接用） |
| yaw 过 ±180 | 目标直接与 `YawTotalAngle` 相减 → 会绕远路 | 误差先 wrap 到 (−180,180]（最短路径） |

> ⚠ 若实车发现视觉 yaw 越追越远 → `VISION_YAW_SIGN` 改回 −1；
> 若视觉端说 pitch 反了 → `SP_FB_PITCH_SIGN` 改回 −1。

### 2026-12-28 pitch 消费符号修正（上位机反馈）

- 上位机确认：它发给下位机的 pitch（角度 / 角速度 / 角加速度）**都是向上为正**；
  云台内部 IMU Pitch 域与它反号 → `robot_cmd.c` `VisionAimSet()` 里
  **`VISION_PITCH_SIGN` +1 → −1**（三个量一起变号）。
- 上报方向不变：`SP_FB_PITCH_SIGN = +1`、`SP_FB_QUAT_PITCH_FLIP = 0`（`tx.pitch = INS.Pitch`）。

---

## 8. 附：双板 CAN 通信速览（云台板 ↔ 底盘板，CAN1）

| CAN ID | 方向 | 结构体 | 内容 |
|---|---|---|---|
| 0x312 | 云台 → 底盘 | `Chassis_Ctrl_Cmd_s` | vx/vy/wz、offset_angle、chassis_mode、chassis_rotate_wz |
| 0x311 | 底盘 → 云台 | `Chassis_Upload_Data_s` | 底盘反馈 |
| 0x350 | 云台 → 底盘 | `Yaw_Ctrl_Cmd_s` | `yaw_target_deg`、`yaw_imu_deg`（YawTotalAngle）、`yaw_gyro`、`enable` |
| 0x351 | 底盘 → 云台 | `Yaw_Upload_Data_s` | `yaw_motor_single_round_angle`、`online` |
| 0x314 | 云台 → 底盘 | `Shoot_Ctrl_Cmd_s` | shoot_mode / load_mode / friction_mode / bullet_speed / shoot_rate … |
| 0x313 | 底盘 → 云台 | `Shoot_Upload_Data_s` | 拨盘角度、转速、电流等发射反馈 |
| 0x352 | 云台 → 底盘 | `RC_Trans_Data_s` | 遥控原始值转发（仅观测） |

> 说明：上下位机（视觉）只走 SP；**云台板 ↔ 底盘板是 CAN**，两板结构体定义在各自 `application/robot_def.h` 中，须保持一致。
