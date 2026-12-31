#ifndef SHOOT_H
#define SHOOT_H

/**
 * @brief 发射初始化,会被RobotInit()调用
 * 
 */
void ShootInit();

/**
 * @brief 发射任务
 * 
 */
void ShootTask();

/**
 * @brief 单发延迟测量: 拨轮上升沿(单发指令发出)时调用, 记录指令时刻
 */
void ShootLatencyKick(void);
/* [1230] age_ms: 触发实际发生在 age_ms 之前 (视觉单发用 SP 帧到达时刻当 t0, 去掉 200Hz 轮询量化) */
void ShootLatencyKickFrom(float age_ms);

/**
 * @brief 单发延迟测量: 1kHz 周期调用, 检测摩擦轮第一次掉速 -> dbg_lat_ms
 */
void ShootLatencyDetect(void);

#endif // SHOOT_H