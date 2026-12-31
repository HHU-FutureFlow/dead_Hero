#include "can_comm.h"
#include "memory.h"
#include "stdlib.h"
#include "crc8.h"
#include "bsp_dwt.h"
#include "bsp_log.h"

/**
 * @brief 重置CAN comm的接收状态和buffer
 *
 * @param ins 需要重置的实例
 */
static void CANCommResetRx(CANCommInstance *ins)
{
    // 当前已经收到的buffer清零
    memset(ins->raw_recvbuf, 0, ins->cur_recv_len);
    ins->recv_state = 0;   // 接收状态重置
    ins->cur_recv_len = 0; // 当前已经收到的长度重置
}

/**
 * @brief cancomm的接收回调函数
 *
 * @param _instance
 */
static void CANCommRxCallback(CANInstance *_instance)
{
    CANCommInstance *comm = (CANCommInstance *)_instance->id; // 注意写法,将can instance的id强制转换为CANCommInstance*类型

    /* [1228] 重同步: 上一帧还没收完(残帧), 但这一包看着就是新的帧头(HEADER + 对的 datalen)
     * → 说明残帧已经断了: 丢掉残帧, 从这一包重新开始收.
     * (原来 recv_state!=0 时连帧头都不认 → 必须等凑满/CRC 失败才复位, 一次丢包会拖累下一帧) */
    if (comm->recv_state && _instance->rx_buff[0] == CAN_COMM_HEADER &&
        _instance->rx_buff[1] == comm->recv_data_len)
    {
        CANCommResetRx(comm);
    }

    /* 当前接收状态判断 */
    if (comm->recv_state == 0)
    {
        if (_instance->rx_buff[0] == CAN_COMM_HEADER && _instance->rx_buff[1] == comm->recv_data_len)
            comm->recv_state = 1; // 设置接收状态为1,说明已经开始接收
        else
            return; // 直接跳过即可
    }

    // 如果已经接收到的长度加上当前一包的长度大于总buf len,说明接收错误
    if (comm->cur_recv_len + _instance->rx_len > comm->recv_buf_len)
    {
        CANCommResetRx(comm);
        return; // 重置状态然后返回
    }

    // 直接把当前接收到的数据接到buffer后面
    memcpy(comm->raw_recvbuf + comm->cur_recv_len, _instance->rx_buff, _instance->rx_len);
    comm->cur_recv_len += _instance->rx_len;

    // 收完这一包以后刚好等于总buf len,说明已经收完了
    if (comm->cur_recv_len == comm->recv_buf_len)
    {
        // tail 对 + crc8 对 → 通过校验, 复制数据到unpack_data中
        if (comm->raw_recvbuf[comm->recv_buf_len - 1] == CAN_COMM_TAIL &&
            comm->raw_recvbuf[comm->recv_buf_len - 2] == crc_8(comm->raw_recvbuf + 2, comm->recv_data_len))
        {
            memcpy(comm->unpacked_recv_data, comm->raw_recvbuf + 2, comm->recv_data_len);
            comm->update_flag = 1;           // 数据更新flag置为1
            DaemonReload(comm->comm_daemon); // 重载daemon,避免数据更新后一直不被读取而导致数据更新不及时
        }
        CANCommResetRx(comm);
        return; // 重置状态然后返回
    }
}

static void CANCommLostCallback(void *cancomm)
{
    CANCommInstance *comm = (CANCommInstance *)cancomm;
    CANCommResetRx(comm);
    LOGWARNING("[can_comm] can comm rx[%d] lost, reset rx state.", &comm->can_ins->rx_id);
}

CANCommInstance *CANCommInit(CANComm_Init_Config_s *comm_config)
{
    CANCommInstance *ins = (CANCommInstance *)malloc(sizeof(CANCommInstance));
    memset(ins, 0, sizeof(CANCommInstance));

    ins->recv_data_len = comm_config->recv_data_len;
    ins->recv_buf_len = comm_config->recv_data_len + CAN_COMM_OFFSET_BYTES; // head + datalen + crc8 + tail
    ins->send_data_len = comm_config->send_data_len;
    ins->send_buf_len = comm_config->send_data_len + CAN_COMM_OFFSET_BYTES;
    ins->raw_sendbuf[0] = CAN_COMM_HEADER;            // head,直接设置避免每次发送都要重新赋值,下面的tail同理
    ins->raw_sendbuf[1] = comm_config->send_data_len; // datalen
    ins->raw_sendbuf[comm_config->send_data_len + CAN_COMM_OFFSET_BYTES - 1] = CAN_COMM_TAIL;
    // can instance的设置
    comm_config->can_config.id = ins; // CANComm的实例指针作为CANInstance的id,回调函数中会用到
    comm_config->can_config.can_module_callback = CANCommRxCallback;
    ins->can_ins = CANRegister(&comm_config->can_config);

    Daemon_Init_Config_s daemon_config = {
        .callback = CANCommLostCallback,
        .owner_id = (void *)ins,
        .reload_count = comm_config->daemon_count,
    };
    ins->comm_daemon = DaemonRegister(&daemon_config);
    return ins;
}

/* [1228] 从 tx_pos 开始把 raw_sendbuf 里剩下的分片发出去.
 * 返回 1 = 整帧发完(状态清掉); 0 = 某个分片没能塞进发送邮箱(CANTransmit 等 1ms 超时),
 *        此时 tx_pos 停在没发出去的那一片上, 下一拍 CANCommSend 会接着发它.
 * 原来的 for 循环: CANTransmit(...) 的返回值被忽略 → 丢一个分片 = 整帧作废,
 * 对端状态机还会因此失步(要等 CRC 失败才复位) → 总线忙时会连续丢控制指令. */
static uint8_t CANCommSendRest(CANCommInstance *instance)
{
    while (instance->tx_pos < instance->send_buf_len)
    {
        uint8_t send_len = (instance->send_buf_len - instance->tx_pos >= 8)
                               ? 8
                               : (uint8_t)(instance->send_buf_len - instance->tx_pos);
        CANSetDLC(instance->can_ins, send_len);
        memcpy(instance->can_ins->tx_buff, instance->raw_sendbuf + instance->tx_pos, send_len);
        if (!CANTransmit(instance->can_ins, 1))
            return 0; /* 没发出去: tx_pos 不动, 下拍续发同一片 (不重发已发的, 也不发半帧) */
        instance->tx_pos = (uint8_t)(instance->tx_pos + send_len);
    }
    instance->tx_pos = 0;
    instance->tx_active = 0;
    return 1;
}

void CANCommSend(CANCommInstance *instance, uint8_t *data)
{
    /* [1228] 上一帧还有分片没发完 → 先把剩下的发完; 本次新数据这一拍先不发(下拍发最新) */
    if (instance->tx_active)
    {
        CANCommSendRest(instance);
        return;
    }

    // 将data copy到raw_sendbuf中,计算crc8
    memcpy(instance->raw_sendbuf + 2, data, instance->send_data_len);
    instance->raw_sendbuf[2 + instance->send_data_len] = crc_8(data, instance->send_data_len);

    // CAN单次发送最大为8字节,如果超过8字节,需要分包发送
    instance->tx_pos = 0;
    instance->tx_active = 1;
    CANCommSendRest(instance);
}

void *CANCommGet(CANCommInstance *instance)
{
    instance->update_flag = 0; // 读取后将更新flag置为0
    return instance->unpacked_recv_data;
}

uint8_t CANCommIsOnline(CANCommInstance *instance)
{
    return DaemonIsOnline(instance->comm_daemon);
}
