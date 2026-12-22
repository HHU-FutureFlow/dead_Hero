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

/**
 * @brief 单发延迟测量: 1kHz 周期调用, 检测摩擦轮第一次掉速 -> dbg_lat_ms
 */
void ShootLatencyDetect(void);

#endif // SHOOT_H