#pragma once
#include <cstdint>

// 字节对齐
#pragma pack(push, 1)

constexpr int TCP_PORT = 8888;
constexpr uint32_t PACKET_MAGIC = 0xAA55AA55; // 校验魔数

constexpr int BODY_JOINT_NUM = 22; // 全身模组数
constexpr int HAND_JOINT_NUM = 7;  // 每只手7自由度

struct BodyData
{
    double joints[BODY_JOINT_NUM];
};
// 数据包
struct HandData
{
    double leftHand[HAND_JOINT_NUM];
    double rightHand[HAND_JOINT_NUM];
};

// 网络包头
struct PacketHeader
{
    uint32_t magic;   // 用于流同步校验，发送方设置为上面的那个值
    uint32_t frameId; // 帧号
    double timestamp; // 采集时间的全局时间戳
    uint32_t dataLen; // 后续数据体长度，暂时不使用
};

// 完整的网络包结构(发送这个)
struct MotionNetPacket
{
    PacketHeader header;
    BodyData body;
    HandData hands;
};

#pragma pack(pop)