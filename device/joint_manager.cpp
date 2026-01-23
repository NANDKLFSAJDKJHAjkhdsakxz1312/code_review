#include "joint_manager.h"

#include <spdlog/spdlog.h>
#include <yaml-cpp/yaml.h>

#include <array>
#include <atomic>
#include <cmath>

#include "basic_struct.h"
#include "device.h"
#include "device_manager.h"

const std::array<uint16_t, MAX_NUM_OF_JOINTS>& JointManager::getStatusWords()
{
  // 从实际关节数据中读取状态字
  for (size_t i = 0; i < jointCount_; ++i)
  {
    if (joints_[i].isValid() && joints_[i].data.status_word)
    {
      statusWords_[i] = *(joints_[i].data.status_word);
    }
    else
    {
      statusWords_[i] = 0;  // 无效关节或空指针时设为0
    }
  }
  return statusWords_;
}

JointManager::JointManager() : jointCount_(0), initialized_(false), primary_brand_(JointBrand::SELF)
{
  statusWords_.fill(0);

  // 初始化关节数组
  for (size_t i = 0; i < MAX_NUM_OF_JOINTS; ++i)
  {
    // 直接修改成员变量
    joints_[i].id_       = static_cast<int>(i);
    joints_[i].slave_id_ = -1;
    joints_[i].setValid(false);
  }
}

bool JointManager::checkJointIsValid(int joint_id, const char* caller_name) const
{
  // 1. 检查索引越界
  if (joint_id < 0 || joint_id >= static_cast<int>(MAX_NUM_OF_JOINTS))
  {
    spdlog::warn("[{}] 无效的关节ID: {}", caller_name, joint_id);
    return false;
  }

  // 2. 检查关节有效标志位
  if (!joints_[joint_id].isValid())
  {
    spdlog::warn("[{}] 关节 {} 无效 (isValid=false)", caller_name, joint_id);
    return false;
  }

  return true;
}

void JointManager::setControlWord(const uint16_t& newControlWords)
{
  controlWords_ = newControlWords;
  for (size_t i = 0; i < jointCount_; ++i)
  {
    if (joints_[i].isValid())
    {
      *joints_[i].data.control_word = controlWords_;
    }
  }
}

void JointManager::setOperationWord(const int8_t& newMode)
{
  mode_ = newMode;
  for (size_t i = 0; i < jointCount_; ++i)
  {
    if (!joints_[i].isValid())
    {
      return;
    }

    if (mode_ != CST_Mode)  // 非CST模式
    {
      *joints_[i].data.mode_of_operation = mode_;
    }
    else if (i < 16)  // CST取前16个关节
    {
      *joints_[i].data.mode_of_operation = mode_;
    }
    else
    {
      spdlog::info("关节{}在腰部以下, 不进入CST模式, 防止跌落", i);
    }
  }
}

bool JointManager::loadFromYaml(const std::string& config_path)
{
  try
  {
    YAML::Node config = YAML::LoadFile(config_path);

    if (!config["joints"] || !config["joints"].IsSequence())
    {
      spdlog::error("YAML配置文件格式错误:未找到有效的joints节点");
      return false;
    }

    clearJoints();
    spdlog::debug("清理完成,jointCount_={}", jointCount_);

    const YAML::Node& joints_node = config["joints"];

    if (joints_node.size() > MAX_NUM_OF_JOINTS)
    {
      spdlog::error("joint_config.xml 关节数量超过预分配大小: {}", MAX_NUM_OF_JOINTS);
      return false;
    }

    for (size_t i = 0; i < joints_node.size(); ++i)
    {
      const YAML::Node& joint_node = joints_node[i];

      int expected_joint_id = static_cast<int>(i);
      int actual_joint_id   = joint_node["joint_id"].as<int>(-1);
      spdlog::debug("关节索引{}: 期望ID={}, 实际ID={}", i, expected_joint_id, actual_joint_id);

      if (actual_joint_id != expected_joint_id)
      {
        spdlog::error("错误:关节ID必须依次排列,索引{}处期望joint_ID为{}，实际为{}",
                      i,
                      expected_joint_id,
                      actual_joint_id);
        return false;
      }

      int slave_id        = joint_node["slave_id"].as<int>(-1);
      int sub_id          = joint_node["sub_id"].as<int>(0);           // 子ID，用于区分同一slave下的不同joint
      int card_slave_id   = joint_node["card_slave_id"].as<int>(-1);   // 电机控制卡的slaveID
      int16_t brake_addr  = joint_node["brake_addr"].as<int16_t>(-1);  // 刹车PDO在控制卡的地址
      int brand           = joint_node["brand"].as<int>(0);            // 电机品牌
      int16_t torque_addr = joint_node["torque_addr"].as<int16_t>(-1);  // 刹车PDO在控制卡的地址

      Joint& joint = joints_[i];  // 获取现有对象的引用
      // 1. 手动更新基类 Device 的成员
      joint.id_       = actual_joint_id;
      joint.slave_id_ = slave_id;
      joint.setValid(false);  // 先置为无效，最后检查过了再 setValid(true)
      // 2. 更新 Joint 类的成员
      joint.sub_id        = sub_id;
      joint.card_slave_id = card_slave_id;
      joint.brake_addr    = brake_addr;
      joint.brand         = static_cast<JointBrand>(brand);
      joint.torque_addr   = torque_addr;

      // 加载关节参数到实例
      if (joint_node["joint_params"])
      {
        if (!loadJointParams(joint_node["joint_params"], joint.params))
        {
          spdlog::error("加载关节 {} 的参数失败，缺少安全关键参数", actual_joint_id);
          return false;
        }
      }
      else
      {
        spdlog::error("关节 {} 缺少 joint_params 节点", actual_joint_id);
        return false;
      }

      if (joint.params.encode_type == EncodeType::DUAL)
      {
        // 对于多圈编码器: 输出端每圈脉冲数 = 2^bits
        joint.roundNum_CNT = 1 << joint.params.bits;
      }
      else if (joint.params.encode_type == EncodeType::SINGLE)
      {
        // 对于单圈编码器: 输出端每圈脉冲数 = 2^bits * 减速比
        joint.roundNum_CNT = (1 << joint.params.bits) * joint.params.ratio;
      }
      joint.zero_position_CNT = joint.roundNum_CNT * (joint.params.zero_position_deg / FULL_CIRCLE_DEG);
      // 对于多圈编码器: 角度转脉冲 = (角度 / 360°) * 每圈脉冲数
      joint.lower_limit_CNT = static_cast<int32_t>(
          joint.zero_position_CNT + (joint.params.lower_limit_deg / FULL_CIRCLE_DEG) * joint.roundNum_CNT);
      joint.upper_limit_CNT = static_cast<int32_t>(
          joint.zero_position_CNT + (joint.params.upper_limit_deg / FULL_CIRCLE_DEG) * joint.roundNum_CNT);
      if (joint.lower_limit_CNT > joint.upper_limit_CNT)
      {
        spdlog::error("关节 {} 设置的关键限位有误", actual_joint_id);
        return false;
      }
      joint.setValid(true);
      jointCount_++;

      spdlog::debug(
          "关节{}处理完成: isValid={}, slave_id={}, sub_id={}, card_slave_id={}, brake_addr={}, brand={}, "
          "jointCount_={}\n",
          actual_joint_id,
          joint.isValid(),
          slave_id,
          sub_id,
          card_slave_id,
          brake_addr,
          static_cast<int>(joint.brand),
          jointCount_);
    }

    // Log all loaded joints
    spdlog::info("成功加载{}个关节配置", jointCount_);

    // 确定主要关节品牌（基于第一个有效关节）
    primary_brand_ = JointBrand::SELF;
    for (size_t i = 0; i < MAX_NUM_OF_JOINTS; ++i)
    {
      if (joints_[i].isValid())
      {
        primary_brand_ = joints_[i].brand;
        break;
      }
    }
    spdlog::info("确定关节品牌为: {}", static_cast<int>(primary_brand_));

    // 详细检查状态
    size_t validCount = 0;
    for (size_t i = 0; i < MAX_NUM_OF_JOINTS; ++i)
    {
      if (joints_[i].isValid())
      {
        validCount++;
        // spdlog::info("遍历有效关节: 关节 {}: ID={}, SlaveID={}, SubID={}, CardID={}, BrakeAddr={},
        // Brand={}", i,
        //              joints_[i].getId(), joints_[i].getSlaveId(), joints_[i].sub_id,
        //              joints_[i].card_slave_id, joints_[i].brake_addr, static_cast<int>(joints_[i].brand));
      }
      else
      {
        spdlog::debug("关节索引{}: 无效", i);
      }
    }

    spdlog::info("统计: 关节数量={}, 有效关节数量={}", jointCount_, validCount);

    initialized_ = true;
    return true;
  } catch (const YAML::Exception& e)
  {
    spdlog::error("YAML解析错误: {}", e.what());
    return false;
  } catch (const std::exception& e)
  {
    spdlog::error("加载关节时发生未知错误: {}", e.what());
    return false;
  }
}

bool JointManager::loadJointParams(const YAML::Node& params_node, JointParam& jointParams)
{
  if (params_node["zero_position_deg"])
  {
    jointParams.zero_position_deg = params_node["zero_position_deg"].as<double>(0.0);
  }
  if (params_node["round_flag"])
  {
    jointParams.round_flag = params_node["round_flag"].as<bool>(false);
  }
  if (params_node["upper_limit_deg"])
  {
    jointParams.upper_limit_deg = params_node["upper_limit_deg"].as<int>(999999);
  }
  if (params_node["lower_limit_deg"])
  {
    jointParams.lower_limit_deg = params_node["lower_limit_deg"].as<int>(-999999);
  }

  // 安全相关参数，必须存在，否则返回错误
  bool success = true;

  if (params_node["ratio"])
  {
    jointParams.ratio = params_node["ratio"].as<int>(1);
  }
  else
  {
    spdlog::error("关节参数缺少 ratio 设置，这是一个安全关键参数");
    success = false;
  }

  if (params_node["bits"])
  {
    jointParams.bits = params_node["bits"].as<int8_t>(16);
  }
  else
  {
    spdlog::error("关节参数缺少 bits 设置，这是一个安全关键参数");
    success = false;
  }

  if (params_node["encoder_type"])
  {
    jointParams.encode_type = static_cast<EncodeType>(params_node["encoder_type"].as<int>(0));
  }
  else
  {
    spdlog::error("关节参数缺少 encoder_type 设置，这是一个安全关键参数");
    success = false;
  }

  return success;
}

void JointManager::fixActualPosition(int joint_id)
{
  if (!checkJointIsValid(joint_id, "fixActualPosition")) return;

  // 检查指针有效性
  if (!joints_[joint_id].data.target_position)
  {
    spdlog::warn("关节 {} 的目标位置指针为空", joint_id);
    return;
  }

  if (joints_[joint_id].data.position_actual_value)
  {
    int32_t actual_position                 = *joints_[joint_id].data.position_actual_value;
    *joints_[joint_id].data.target_position = actual_position;
    spdlog::debug("关节 {} 设置目标位置为实际位置: {}", joint_id, actual_position);
  }
}

void JointManager::setTargetPosition_CNT(int joint_id, int32_t target_position)
{
  if (!checkJointIsValid(joint_id, "setTargetPosition_CNT")) return;

  if (!joints_[joint_id].data.target_position)
  {
    spdlog::warn("关节 {} 的目标位置指针为空", joint_id);
    return;
  }

  if (!isPositionExceedingLimits(joint_id, target_position))
    *joints_[joint_id].data.target_position = target_position;
  else
    spdlog::warn("关节 {} 目标位置 {} 超出限位范围 [{}, {}], 本次命令无效",
                 joint_id,
                 target_position,
                 joints_[joint_id].lower_limit_CNT,
                 joints_[joint_id].upper_limit_CNT);
}

void JointManager::setTargetPosition_RAD(int joint_id, double target_position_rad)
{
  if (!checkJointIsValid(joint_id, "setTargetPosition_RAD")) return;

  if (!joints_[joint_id].data.target_position)
  {
    spdlog::warn("关节 {} 的目标位置指针为空", joint_id);
    return;
  }

  int32_t target_position = convertRadToCNT(&joints_[joint_id], target_position_rad);

  if (!isPositionExceedingLimits(joint_id, target_position))
    *joints_[joint_id].data.target_position = target_position;
  else
    spdlog::warn("关节 {} 目标位置 {} rad 超出限位范围, 本次命令无效", joint_id, target_position_rad);
}

void JointManager::setTargetPosition_DEG(int joint_id, double target_position_deg)
{
  if (!checkJointIsValid(joint_id, "setTargetPosition_DEG")) return;

  if (!joints_[joint_id].data.target_position)
  {
    spdlog::warn("关节 {} 的目标位置指针为空", joint_id);
    return;
  }

  int32_t target_position = convertDegToCNT(&joints_[joint_id], target_position_deg);

  if (!isPositionExceedingLimits(joint_id, target_position))
    *joints_[joint_id].data.target_position = target_position;
  else
    spdlog::warn("关节 {} 目标位置 {} deg 超出限位范围, 本次命令无效", joint_id, target_position_deg);
}

void JointManager::setTargetVelocity_CNT(int joint_id, int32_t target_velocity)
{
  if (!checkJointIsValid(joint_id, "setTargetVelocity_CNT")) return;

  if (!joints_[joint_id].data.target_velocity)
  {
    spdlog::warn("关节 {} 的目标速度指针为空", joint_id);
    return;
  }

  if (joints_[joint_id].data.position_actual_value)
  {
    int32_t actual_position = *joints_[joint_id].data.position_actual_value;
    if (!isPositionExceedingLimits(joint_id, actual_position))
    {
      *joints_[joint_id].data.target_velocity = target_velocity;
    }
    else
    {
      spdlog::warn("关节 {} 实际位置 {} 超出限位范围，目标角度速度归零", joint_id, actual_position);
      *joints_[joint_id].data.target_velocity = 0;
    }
  }
}

void JointManager::setTargetVelocity_RAD(int joint_id, double target_velocity)
{
  if (!checkJointIsValid(joint_id, "setTargetVelocity_RAD")) return;

  if (!joints_[joint_id].data.target_velocity)
  {
    spdlog::warn("关节 {} 的目标速度指针为空", joint_id);
    return;
  }

  if (joints_[joint_id].data.position_actual_value)
  {
    int32_t actual_position = *joints_[joint_id].data.position_actual_value;
    if (!isPositionExceedingLimits(joint_id, actual_position))
    {
      double target_velocity_CNT              = convertRadToCNT(&joints_[joint_id], target_velocity);
      *joints_[joint_id].data.target_velocity = static_cast<int32_t>(target_velocity_CNT);
    }
    else
    {
      spdlog::warn("关节 {} 实际位置 {} 超出限位范围，目标弧度速度归零", joint_id, actual_position);
      *joints_[joint_id].data.target_velocity = 0;
    }
  }
}

void JointManager::setTargetTorque_NM(int joint_id, double target_torque)
{
  if (!checkJointIsValid(joint_id, "setTargetTorque_NM")) return;

  if (!joints_[joint_id].data.target_torque)
  {
    spdlog::warn("关节 {} 的目标力矩指针为空", joint_id);
    return;
  }

  if (joints_[joint_id].data.position_actual_value)
  {
    int32_t actual_position = *joints_[joint_id].data.position_actual_value;
    if (!isPositionExceedingLimits(joint_id, actual_position))
    {
      double target_torque_corrected        = target_torque * TORQUE_SCALE_SENSOR;
      *joints_[joint_id].data.target_torque = static_cast<int32_t>(target_torque_corrected);
    }
    else
    {
      spdlog::warn("关节 {} 实际位置 {} 超出限位范围，目标力矩归零", joint_id, actual_position);
      *joints_[joint_id].data.target_torque = 0;
    }
  }
}

int32_t JointManager::convertDegToCNT(Joint* joint_, double input_deg)
{
  return static_cast<int32_t>((input_deg / (FULL_CIRCLE_DEG)) * joint_->roundNum_CNT);
}

int32_t JointManager::convertRadToCNT(Joint* joint_, double input_rad)
{
  return static_cast<int32_t>((input_rad / (2 * M_PI)) * joint_->roundNum_CNT);
}

double JointManager::convertCNTToDeg(Joint* joint_, int32_t input_cnt)
{
  return static_cast<double>(input_cnt) / joint_->roundNum_CNT * (FULL_CIRCLE_DEG);
}

double JointManager::convertCNTToRad(Joint* joint_, int32_t input_cnt)
{
  return static_cast<double>(input_cnt) / joint_->roundNum_CNT * (2 * M_PI);
}

double JointManager::getZeroPosition_DEG(int joint_id) const
{
  if (!checkJointIsValid(joint_id, "getZeroPosition_DEG")) return 0.0;
  return joints_[joint_id].params.zero_position_deg;
}

const double JointManager::getJointPosRad(size_t index) const
{
  const Joint* joint = getJoint(index);
  // 必须判空，否则非法索引会导致崩溃
  if (!joint) return 0.0;

  return (joint->getActualDeg() / FULL_CIRCLE_DEG) * 2.0 * M_PI;
}

const double JointManager::getJointVelRad(size_t index) const
{
  const Joint* joint = getJoint(index);
  if (!joint) return 0.0;

  // 检查内部数据指针是否有效
  if (!joint->data.velocity_actual_value) return 0.0;

  const auto& roundNum = joint->roundNum_CNT;
  // 防止除以0 (虽然配置正确时不应该发生，但安全起见)
  if (roundNum == 0) return 0.0;

  auto dqi = static_cast<double>(*joint->data.velocity_actual_value);
  return (dqi / roundNum) * 2.0 * M_PI;
}

const double JointManager::getJointTau(size_t index) const
{
  const Joint* joint = getJoint(index);
  if (!joint) return 0.0;

  const auto& data = joint->data;
  if (!data.torque_actual_value)
  {
    // 指针为空时返回0，或者根据需要打印一次性的debug日志
    return 0.0;
  }

  auto taui = static_cast<double>(*data.torque_actual_value);
  return taui / TORQUE_SCALE_MOTOR;
}

const double JointManager::getJointTauMotor(size_t index) const
{
  const Joint* joint = getJoint(index);
  if (!joint) return 0.0;

  const auto& data = joint->data;
  if (!data.torque_motor_value)
  {
    return 0.0;
  }

  auto taui = static_cast<double>(*data.torque_motor_value);
  return taui / TORQUE_SCALE_SENSOR;
}

bool JointManager::isPositionExceedingLimits(int joint_id, int32_t position) const
{
  const Joint* joint = getJointById(joint_id);

  if (!joint)
  {
    return false;  // 无效关节不进行限位检查
  }

  return (position > joint->upper_limit_CNT) || (position < joint->lower_limit_CNT);
}

void JointManager::clearJoints()
{
  spdlog::debug("开始清理关节数据, 当前jointCount_={}", jointCount_);
  size_t clearedCount = 0;
  for (size_t i = 0; i < MAX_NUM_OF_JOINTS; ++i)
  {
    if (joints_[i].isValid())
    {
      joints_[i].setValid(false);
      clearedCount++;
      spdlog::debug("清理关节索引{}", i);
    }
  }
  jointCount_  = 0;
  initialized_ = false;
  spdlog::debug("清理完成，清除了{}个关节, jointCount_已重置为0", clearedCount);
}

void JointManager::debugJointStatus() const
{
  spdlog::info("=== 关节状态调试信息 ===");
  for (size_t i = 0; i < jointCount_; ++i)
  {
    spdlog::info("关节索引 {}: 有效={}, ID={}, SlaveID={}, Brand={}",
                 i,
                 joints_[i].isValid(),
                 joints_[i].isValid() ? joints_[i].getId() : -1,
                 joints_[i].isValid() ? joints_[i].getSlaveId() : -1,
                 joints_[i].isValid() ? static_cast<int>(joints_[i].brand) : -1);
  }
  spdlog::info("========================");
}

void JointManager::lockBrake(int joint_id)
{
  if (!checkJointIsValid(joint_id, "lockBrake")) return;

  if (!joints_[joint_id].data.brake_ctrl)
  {
    spdlog::warn("关节 {} 的锁抱闸控制指针为空", joint_id);
    return;
  }

  *joints_[joint_id].data.brake_ctrl = 0;
}

void JointManager::unlockBrake(int joint_id)
{
  if (!checkJointIsValid(joint_id, "unlockBrake")) return;

  if (!joints_[joint_id].data.brake_ctrl)
  {
    spdlog::warn("关节 {} 的解抱闸控制指针为空", joint_id);
    return;
  }

  *joints_[joint_id].data.brake_ctrl = 0x1;
}

bool JointManager::saveZeroPosition()
{
  for (size_t i = 0; i < jointCount_; ++i)
  {
    if (joints_[i].params.encode_type == EncodeType::SELF_SINGLE)
    {
      if (joints_[i].data.position_actual_value)
      {
        joints_[i].zero_position_CNT = *joints_[i].data.position_actual_value;

        joints_[i].lower_limit_CNT = static_cast<int32_t>(
            joints_[i].zero_position_CNT +
            (joints_[i].params.lower_limit_deg / FULL_CIRCLE_DEG) * joints_[i].roundNum_CNT);
        joints_[i].upper_limit_CNT = static_cast<int32_t>(
            joints_[i].zero_position_CNT +
            (joints_[i].params.upper_limit_deg / FULL_CIRCLE_DEG) * joints_[i].roundNum_CNT);
      }
    }
    else
    {
      spdlog::warn("only self single encoder could use this func");
      return false;
    }
  }
  spdlog::info("JointManager::saveZeroPosition() OK");
  return true;
}

const std::array<double, MAX_NUM_OF_JOINTS> JointManager::getZeroPositionRAD() const
{
  std::array<double, MAX_NUM_OF_JOINTS> zero;
  zero.fill(0.0);
  for (auto i = 0; i < jointCount_; ++i)
  {
    zero.at(i) = joints_.at(i).params.zero_position_deg / 180.0 * M_PI;
  }
  return zero;
}