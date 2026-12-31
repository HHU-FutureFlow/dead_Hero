#include "motor_task.h"
#include "robot_def.h"
#include "LK9025.h"
#include "HT04.h"
#include "dji_motor.h"
#include "n630.h"
#include "step_motor.h"
#include "servo_motor.h"
#include "power_control.h"
#include "dmmotor.h"

void MotorControlTask()
{
    DJIMotorControl();

#if CHASSIS_USE_N630_VESC
    N630MotorControl();
#else
    /* [1228] CAN1 降载: 0x200 电流控制帧原为 1kHz(1000 帧/s) → 降到 500Hz(隔一拍发一次).
     *   CAN1 上有 4 个 M3508 的 1kHz 反馈(4000帧/s) + 板间通信, 1kHz 控制帧时总线 ~98% 饱和,
     *   板间控制指令(0x312)挤不进去会丢/卡 → 车"踩杆没反应". 500Hz 对 M3508 电流环足够. */
    static uint8_t pc_div;
    if (++pc_div >= 2)
    {
        pc_div = 0;
        PowerControl();
    }
#endif
    DMMotorControl();

    // LKMotorControl();
}
