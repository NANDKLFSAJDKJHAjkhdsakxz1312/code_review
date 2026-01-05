#pragma once
#include <cstdint>

// 字节对齐
#pragma pack(push, 1)
// 端口定义
static constexpr int PORT_BODY         = 8888;
static constexpr int PORT_HAND         = 9999;
static constexpr uint32_t PACKET_MAGIC = 0xAA55AA55;

constexpr int ARM_JOINT_NUM     = 7;  // 手臂模组数
constexpr int NECK_JOINT_NUM    = 2;  // 脖子模组数
constexpr int TORSO_JOINT_NUM   = 4;  // 躯干模组数
constexpr int CHASSIS_WHEEL_NUM = 2;  // 底盘驱动轮数

constexpr int HAND_JOINT_NUM = 7;  // 每只手7自由度

struct BodyData {
  double rightArm[ARM_JOINT_NUM]         = {0.0};
  double leftArm[ARM_JOINT_NUM]          = {0.0};
  double neck[NECK_JOINT_NUM]            = {0.0};
  double torso[TORSO_JOINT_NUM]          = {0.0};
  double chassisWheel[CHASSIS_WHEEL_NUM] = {0.0};
};
// 数据包
struct HandData {
  double leftHand[HAND_JOINT_NUM]  = {0.0};
  double rightHand[HAND_JOINT_NUM] = {0.0};
};

// 网络包头
struct PacketHeader {
  uint32_t magic;    // 用于流同步校验，发送方设置为上面的那个值
  uint32_t frameId;  // 帧号
  double timestamp;  // 采集时间的全局时间戳
  uint32_t dataLen;  // 后续数据体长度，暂时不使用
};

// 完整的网络包结构(发送这个)
struct MotionNetPacket_body {
  PacketHeader header;
  BodyData body;
};
struct MotionNetPacket_hand {
  PacketHeader header;
  HandData hands;
};
#pragma pack(pop)