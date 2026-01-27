#ifndef JOINT_MANAGER_H
#define JOINT_MANAGER_H

#include <spdlog/spdlog.h>
#include <yaml-cpp/yaml.h>

#include <array>
#include <atomic>
#include <cmath>

#include "device/device.h"
#include "device/basic_struct.h"

// 实际上需要连接和读取的关节数量
// static const size_t NUM_OF_JOINTS = 16;
// static const size_t NUM_OF_HANDS = 2;
static const int8_t TORQUE_SCALE_SENSOR = 100;
static const int16_t TORQUE_SCALE_MOTOR = 1000;

class JointManager {
 private:
  std::array<Joint, MAX_NUM_OF_JOINTS> joints_;
  size_t jointCount_;
  bool initialized_;
  JointBrand primary_brand_;  // 主要关节品牌

  // 预分配状态字和控制字数组
  std::array<uint16_t, MAX_NUM_OF_JOINTS> statusWords_;
  std::atomic<uint16_t> controlWords_{0};
  std::atomic<int8_t> mode_;

  bool checkJointIsValid(int joint_id, const char* caller_name) const;

 public:
  JointManager();

  size_t getJointCount() const { return jointCount_; }
  bool isInitialized() const { return initialized_; }
  JointBrand getPrimaryBrand() const { return primary_brand_; }

  // 安全地通过 ID 获取关节
  Joint* getJointById(int joint_id)
  {
    if (joint_id < 0) return nullptr;  // 防止负数转 size_t 溢出
    return getJoint(static_cast<size_t>(joint_id));
  }

  const Joint* getJointById(int joint_id) const
  {
    if (joint_id < 0) return nullptr;
    return getJoint(static_cast<size_t>(joint_id));
  }

  // 安全地通过索引获取关节
  Joint* getJoint(size_t index)
  {
    // 1. 物理数组边界检查 (MAX_NUM_OF_JOINTS)
    if (index >= MAX_NUM_OF_JOINTS) return nullptr;

    // 2. 逻辑数量检查 (jointCount_)
    if (index >= jointCount_) return nullptr;

    // 3. 有效性检查
    if (!joints_[index].isValid()) return nullptr;

    return &joints_[index];
  }

  const Joint* getJoint(size_t index) const
  {
    if (index >= MAX_NUM_OF_JOINTS) return nullptr;
    if (index >= jointCount_) return nullptr;
    if (!joints_[index].isValid()) return nullptr;
    return &joints_[index];
  }

  JointParam& getJointParamsRef(size_t index) { return joints_[index].params; }

  const JointParam& getJointParamsRef(size_t index) const { return joints_[index].params; }

  MotorDatagram& getMotorDataRef(size_t index) { return joints_[index].data; }

  const MotorDatagram& getMotorDataRef(size_t index) const { return joints_[index].data; }

  const std::array<uint16_t, MAX_NUM_OF_JOINTS>& getStatusWords();
  void setControlWord(const uint16_t& newControlWords);
  void setOperationWord(const int8_t& newMode);
  bool loadFromYaml(const std::string& config_path);
  bool loadJointParams(const YAML::Node& params_node, JointParam& jointParams);
  void fixActualPosition(int joint_id);
  void setTargetPosition_CNT(int joint_id, int32_t target_position);
  void setTargetPosition_RAD(int joint_id, double target_position_rad);
  void setTargetPosition_DEG(int joint_id, double target_position_deg);
  void setTargetVelocity_CNT(int joint_id, int32_t target_velocity);
  void setTargetVelocity_RAD(int joint_id, double target_velocity);
  void setTargetTorque_NM(int joint_id, double target_torque);
  int32_t convertDegToCNT(Joint* joint_, double input_deg);
  int32_t convertRadToCNT(Joint* joint_, double input_rad);
  double convertCNTToDeg(Joint* joint_, int32_t input_cnt);
  double convertCNTToRad(Joint* joint_, int32_t input_cnt);
  double getZeroPosition_DEG(int joint_id) const;
  const double getJointPosRad(size_t index) const;
  const double getJointVelRad(size_t index) const;
  const double getJointTau(size_t index) const;
  const double getJointTauMotor(size_t index) const;
  bool isPositionExceedingLimits(int joint_id, int32_t position) const;
  void clearJoints();
  void debugJointStatus() const;

  void lockBrake(int joint_id);
  void unlockBrake(int joint_id);
  bool saveZeroPosition();  // fan
  const std::array<double, MAX_NUM_OF_JOINTS> getZeroPositionRAD() const;
  // fan

  // 遍历有效关节的辅助方法
  template <typename Func>
  void forEachJoint(Func func)
  {
    for (size_t i = 0; i < jointCount_; ++i)
    {
      if (joints_[i].isValid())
      {
        func(joints_[i], i);
      }
      else
      {
        spdlog::debug("跳过无效关节: 索引 {}", i);
      }
    }
  }

  template <typename Func>
  void forEachJoint(Func func) const
  {
    for (size_t i = 0; i < jointCount_; ++i)
    {
      if (joints_[i].isValid())
      {
        func(joints_[i], i);
      }
      else
      {
        spdlog::debug("跳过无效关节: 索引 {}", i);
      }
    }
  }
};

#endif
