#include <spdlog/spdlog.h>
#include <yaml-cpp/yaml.h>

#include <array>
#include <atomic>
#include <cmath>

#include "basic_struct.h"
#include "device.h"
#include "device_manager.h"

const std::array<uint16_t, NUM_OF_JOINTS> &JointManager::getStatusWords()
{
  // 从实际关节数据中读取状态字
  for (size_t i = 0; i < NUM_OF_JOINTS; ++i)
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

void JointManager::setControlWord(const uint16_t &newControlWords)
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

void JointManager::setOperationWord(const int8_t &newMode)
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

bool JointManager::loadFromYaml(const std::string &config_path)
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

    const YAML::Node &joints_node = config["joints"];

    if (joints_node.size() > NUM_OF_JOINTS)
    {
      spdlog::error("joint_config.xml 关节数量超过预分配大小: {}", NUM_OF_JOINTS);
      return false;
    }

    for (size_t i = 0; i < joints_node.size(); ++i)
    {
      const YAML::Node &joint_node = joints_node[i];

      int expected_joint_id = static_cast<int>(i);
      int actual_joint_id   = joint_node["joint_id"].as<int>(-1);
      spdlog::debug("关节索引{}: 期望ID={}, 实际ID={}", i, expected_joint_id, actual_joint_id);

      if (actual_joint_id != expected_joint_id)
      {
        spdlog::error("错误:关节ID必须依次排列,索引{}处期望joint_ID为{}，实际为{}", i, expected_joint_id,
                      actual_joint_id);
        return false;
      }

      int slave_id        = joint_node["slave_id"].as<int>(-1);
      int sub_id          = joint_node["sub_id"].as<int>(0);            // 子ID，用于区分同一slave下的不同joint
      int card_slave_id   = joint_node["card_slave_id"].as<int>(-1);    // 电机控制卡的slaveID
      int16_t brake_addr  = joint_node["brake_addr"].as<int16_t>(-1);   // 刹车PDO在控制卡的地址
      int brand           = joint_node["brand"].as<int>(0);             // 电机品牌
      int16_t torque_addr = joint_node["torque_addr"].as<int16_t>(-1);  // 刹车PDO在控制卡的地址
      // 直接使用实例而非指针
      Joint &joint        = joints_[i];
      joint               = Joint(actual_joint_id, slave_id);  // 重新构造
      joint.sub_id        = sub_id;                            // 保存子ID
      joint.card_slave_id = card_slave_id;                     // 保存控制卡ID
      joint.brake_addr    = brake_addr;                        // 保存刹车地址
      joint.brand         = static_cast<JointBrand>(brand);    // 保存品牌信息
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
        joint.roundNum_CNT      = 1 << joint.params.bits;
        joint.zero_position_CNT = joint.roundNum_CNT * (joint.params.zero_position_deg / FULL_CIRCLE_DEG);
        // 对于多圈编码器: 角度转脉冲 = (角度 / 360°) * 每圈脉冲数
        joint.lower_limit_CNT = static_cast<int32_t>(
            joint.zero_position_CNT + (joint.params.lower_limit_deg / FULL_CIRCLE_DEG) * joint.roundNum_CNT);
        joint.upper_limit_CNT = static_cast<int32_t>(
            joint.zero_position_CNT + (joint.params.upper_limit_deg / FULL_CIRCLE_DEG) * joint.roundNum_CNT);
      }
      else if (joint.params.encode_type == EncodeType::SINGLE)
      {
        // 对于单圈编码器: 输出端每圈脉冲数 = 2^bits * 减速比
        joint.roundNum_CNT      = (1 << joint.params.bits) * joint.params.ratio;
        joint.zero_position_CNT = joint.roundNum_CNT * (joint.params.zero_position_deg / FULL_CIRCLE_DEG);
        // 对于多圈编码器: 角度转脉冲 = (角度 / 360°) * 每圈脉冲数
        joint.lower_limit_CNT = static_cast<int32_t>(
            joint.zero_position_CNT + (joint.params.lower_limit_deg / FULL_CIRCLE_DEG) * joint.roundNum_CNT);
        joint.upper_limit_CNT = static_cast<int32_t>(
            joint.zero_position_CNT + (joint.params.upper_limit_deg / FULL_CIRCLE_DEG) * joint.roundNum_CNT);
      }
      else if (joint.params.encode_type == EncodeType::SELF_SINGLE)
      {
        // 对于单圈编码器: 输出端每圈脉冲数 = 2^bits * 减速比
        joint.roundNum_CNT = (1 << joint.params.bits) * joint.params.ratio;
      }
      if (joint.params.lower_limit_deg >= joint.params.upper_limit_deg || joint.params.lower_limit_deg >= 0 ||
          joint.params.upper_limit_deg <= 0)
      {
        spdlog::error("关节 {} 设置的关键限位有误", actual_joint_id);
        return false;
      }

      joint.setValid(true);
      jointCount_++;

      spdlog::debug(
          "关节{}处理完成: isValid={}, slave_id={}, sub_id={}, card_slave_id={}, brake_addr={}, brand={}, "
          "jointCount_={}\n",
          actual_joint_id, joint.isValid(), slave_id, sub_id, card_slave_id, brake_addr, static_cast<int>(joint.brand),
          jointCount_);
    }

    // Log all loaded joints
    spdlog::info("成功加载{}个关节配置", jointCount_);

    // 确定主要关节品牌（基于第一个有效关节）
    primary_brand_ = JointBrand::SELF;
    for (size_t i = 0; i < NUM_OF_JOINTS; ++i)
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
    for (size_t i = 0; i < NUM_OF_JOINTS; ++i)
    {
      if (joints_[i].isValid())
      {
        validCount++;
        spdlog::info("关节{}: ID={}, SlID={}, SbID={}, CdID={}, Brak={}, Brad={}", i,
                     joints_[i].getId(), joints_[i].getSlaveId(), joints_[i].sub_id, joints_[i].card_slave_id,
                     joints_[i].brake_addr, static_cast<int>(joints_[i].brand));
      }
      else
      {
        spdlog::debug("关节索引{}: 无效", i);
      }
    }

    spdlog::info("统计: 关节数量={}, 有效关节数量={}", jointCount_, validCount);

    initialized_ = true;
    return true;
  } catch (const YAML::Exception &e)
  {
    spdlog::error("YAML解析错误: {}", e.what());
    return false;
  } catch (const std::exception &e)
  {
    spdlog::error("加载关节时发生未知错误: {}", e.what());
    return false;
  }
}

bool JointManager::loadJointParams(const YAML::Node &params_node, JointParam &jointParams)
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

void JointManager::setActualPosition(int joint_id)
{
  if (joint_id < 0 || joint_id >= static_cast<int>(jointCount_))
  {
    spdlog::warn("无效的关节ID: {}", joint_id);
    return;
  }

  if (!joints_[joint_id].isValid())
  {
    spdlog::warn("关节 {} 无效", joint_id);
    return;
  }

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
  if (joint_id < 0 || joint_id >= static_cast<int>(jointCount_))
  {
    spdlog::warn("无效的关节ID: {}", joint_id);
    return;
  }

  if (!joints_[joint_id].isValid())
    if (!joints_[joint_id].isValid())
    {
      spdlog::warn("关节 {} 无效", joint_id);
      return;
    }

  // 检查指针有效性
  if (!joints_[joint_id].data.target_position)
  {
    spdlog::warn("关节 {} 的目标位置指针为空", joint_id);
    return;
  }

  // 限制目标位置在允许范围内
  int32_t limited_position = limitTargetPosition_CNT(joint_id, target_position);

  // spdlog::debug("关节 {} 目标位置 {} ", joint_id, target_position);
  // 设置目标位置
  *joints_[joint_id].data.target_position = limited_position;
}

void JointManager::setTargetPosition_RAD(int joint_id, double target_position_rad)
{
  if (joint_id < 0 || joint_id >= static_cast<int>(jointCount_))
  {
    spdlog::warn("无效的关节ID: {}", joint_id);
    return;
  }

  if (!joints_[joint_id].isValid())
    if (!joints_[joint_id].isValid())
    {
      spdlog::warn("关节 {} 无效", joint_id);
      return;
    }

  // 检查指针有效性
  if (!joints_[joint_id].data.target_position)
  {
    spdlog::warn("关节 {} 的目标位置指针为空", joint_id);
    return;
  }

  int32_t target_position = convertRadToCNT(&joints_[joint_id], target_position_rad);

  // 限制目标位置在允许范围内
  int32_t limited_position = limitTargetPosition_CNT(joint_id, target_position);

  // spdlog::debug("关节 {} 目标弧度 {} ", joint_id, target_position_rad);

  // 设置目标位置
  *joints_[joint_id].data.target_position = limited_position;
}

void JointManager::setTargetPosition_DEG(int joint_id, double target_position_deg)
{
  if (joint_id < 0 || joint_id >= static_cast<int>(jointCount_))
  {
    spdlog::warn("无效的关节ID: {}", joint_id);
    return;
  }

  if (!joints_[joint_id].isValid())
    if (!joints_[joint_id].isValid())
    {
      spdlog::warn("关节 {} 无效", joint_id);
      return;
    }

  // 检查指针有效性
  if (!joints_[joint_id].data.target_position)
  {
    spdlog::warn("关节 {} 的目标位置指针为空", joint_id);
    return;
  }

  int32_t target_position = convertDegToCNT(&joints_[joint_id], target_position_deg);

  // 限制目标位置在允许范围内
  int32_t limited_position = limitTargetPosition_CNT(joint_id, target_position);

  // spdlog::debug("关节 {} 目标角度 {} ", joint_id, target_position_deg);

  // 设置目标位置
  *joints_[joint_id].data.target_position = limited_position;
}

void JointManager::setTargetVelocity_CNT(int joint_id, int32_t target_velocity)
{
  if (joint_id < 0 || joint_id >= static_cast<int>(jointCount_))
  {
    spdlog::warn("无效的关节ID: {}", joint_id);
    return;
  }

  if (!joints_[joint_id].isValid())
  {
    spdlog::warn("关节 {} 无效", joint_id);
    return;
  }

  // 检查指针有效性
  if (!joints_[joint_id].data.target_velocity)
  {
    spdlog::warn("关节 {} 的目标速度指针为空", joint_id);
    return;
  }

  // 检查实际位置是否超出限位范围
  if (joints_[joint_id].data.position_actual_value)
  {
    int32_t actual_position = *joints_[joint_id].data.position_actual_value;

    if (isPositionExceedingLimits(joint_id, actual_position))
    {
      spdlog::warn("关节 {} 实际位置 {} 超出限位范围，目标速度归零", joint_id, actual_position);
      *joints_[joint_id].data.target_velocity = 0;
      return;
    }
  }

  // 设置目标速度
  *joints_[joint_id].data.target_velocity = target_velocity;
}

void JointManager::setTargetVelocity_RAD(int joint_id, double target_velocity)
{
  if (joint_id < 0 || joint_id >= static_cast<int>(jointCount_))
  {
    spdlog::warn("无效的关节ID: {}", joint_id);
    return;
  }

  if (!joints_[joint_id].isValid())
  {
    spdlog::warn("关节 {} 无效", joint_id);
    return;
  }

  // 检查指针有效性
  if (!joints_[joint_id].data.target_velocity)
  {
    spdlog::warn("关节 {} 的目标速度指针为空", joint_id);
    return;
  }

  // 检查实际位置是否超出限位范围
  if (joints_[joint_id].data.position_actual_value)
  {
    int32_t actual_position = *joints_[joint_id].data.position_actual_value;

    if (isPositionExceedingLimits(joint_id, actual_position))
    {
      spdlog::warn("关节 {} 实际位置 {} 超出限位范围，目标速度归零", joint_id, actual_position);
      *joints_[joint_id].data.target_velocity = 0;
      return;
    }
  }

  double target_velocity_CNT = convertRadToCNT(&joints_[joint_id], target_velocity);
  spdlog::debug("关节 {} 设置目标速度为 {} rad/s )", joint_id, target_velocity);
  // 设置目标速度
  *joints_[joint_id].data.target_velocity = static_cast<int32_t>(target_velocity_CNT);
}

void JointManager::setTargetTorque_NM(int joint_id, double target_torque)
{
  if (joint_id < 0 || joint_id >= static_cast<int>(jointCount_))
  {
    spdlog::warn("无效的关节ID: {}", joint_id);
    return;
  }

  if (!joints_[joint_id].isValid())
  {
    spdlog::warn("关节 {} 无效", joint_id);
    return;
  }

  // 检查指针有效性
  if (!joints_[joint_id].data.target_torque)
  {
    spdlog::warn("关节 {} 的目标力矩指针为空", joint_id);
    return;
  }

  // 检查实际位置是否超出限位范围
  // if (joints_[joint_id].data.position_actual_value)
  // {
  //   int32_t actual_position = *joints_[joint_id].data.position_actual_value;

  //   if (isPositionExceedingLimits(joint_id, actual_position))
  //   {
  //     spdlog::warn("关节 {} 实际位置 {} 超出限位范围，目标力矩归零", joint_id, actual_position);
  //     *joints_[joint_id].data.target_torque = 0;
  //     return;
  //   }
  // }

  if (joint_id == 0)
  {
    // spdlog::info("关节 {} 设置目标力矩为 {} (N*m)", joint_id, target_torque);
  }

  double target_torque_corrected = target_torque * TORQUE_SCALE_SENSOR;
  // 设置目标力矩
  *joints_[joint_id].data.target_torque = static_cast<int32_t>(target_torque_corrected);
}

void JointManager::clearJoints()
{
  spdlog::debug("开始清理关节数据, 当前jointCount_={}", jointCount_);
  size_t clearedCount = 0;
  for (size_t i = 0; i < NUM_OF_JOINTS; ++i)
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
  for (size_t i = 0; i < NUM_OF_JOINTS; ++i)
  {
    spdlog::info("关节索引 {}: 有效={}, ID={}, SlaveID={}, Brand={}", i, joints_[i].isValid(),
                 joints_[i].isValid() ? joints_[i].getId() : -1, joints_[i].isValid() ? joints_[i].getSlaveId() : -1,
                 joints_[i].isValid() ? static_cast<int>(joints_[i].brand) : -1);
  }
  spdlog::info("========================");
}

const double JointManager::getZeroPosition_DEG(int joint_id) const
{
  if (joint_id < 0 || joint_id >= static_cast<int>(NUM_OF_JOINTS))
  {
    spdlog::warn("无效的关节ID: {}", joint_id);
    return 0;
  }

  if (!joints_[joint_id].isValid())
  {
    spdlog::warn("关节 {} 无效", joint_id);
    return 0;
  }

  return joints_[joint_id].params.zero_position_deg;
}

const std::array<double, NUM_OF_JOINTS> JointManager::getZeroPositionRAD() const
{
  std::array<double, NUM_OF_JOINTS> zero_pos;
  for (size_t i = 0; i < NUM_OF_JOINTS; ++i)
  {
    zero_pos.at(i) = joints_.at(i).params.zero_position_deg * M_PI / 180;
  }
  return zero_pos;
}

const double JointManager::getJointPosRad(size_t index) const
{
  return (getJointById(index)->getActualDeg() / FULL_CIRCLE_DEG) * 2.0 * M_PI;
}

const double JointManager::getJointVelRad(size_t index) const
{
  const Joint *joint   = getJointById(index);
  const auto &roundNum = joint->roundNum_CNT;

  auto dqi = static_cast<double>(*joint->data.velocity_actual_value);
  return (dqi / roundNum / joint->params.ratio) * 2.0 * M_PI; // TODO
}

const double JointManager::getJointTau(size_t index) const
{
  const auto &data = getJointById(index)->data;
  if (!data.torque_actual_value)
  {
    printf("[ERROR] joint %ld torque_actual_value = nullptr!!\n", index);
    return 0;
  }

  auto taui = static_cast<double>(*data.torque_actual_value);
  // if(index == 0)
  // {
  // printf("joints_manager.h->getJointTau->tau0=%d\n",*data.torque_actual_value);
  // }

  return taui / TORQUE_SCALE_MOTOR;
}

const double JointManager::getJointTauMotor(size_t index) const
{
  const auto &data = getJointById(index)->data;
  auto taui        = static_cast<double>(*data.torque_motor_value);
  return taui / TORQUE_SCALE_SENSOR;
}

bool JointManager::isPositionExceedingLimits(int joint_id, int32_t position) const
{
  if (joint_id < 0 || joint_id >= static_cast<int>(jointCount_) || !joints_[joint_id].isValid())
  {
    return false;  // 无效关节不进行限位检查
  }

  return (position > joints_[joint_id].upper_limit_CNT) || (position < joints_[joint_id].lower_limit_CNT);
}

int32_t JointManager::limitTargetPosition_CNT(int joint_id, int32_t target_position) const
{
  if (joint_id < 0 || joint_id >= static_cast<int>(jointCount_) || !joints_[joint_id].isValid())
  {
    return target_position;  // 无效关节直接返回原值
  }

  int32_t limited_position = target_position;
  bool limited             = false;

  if (target_position > joints_[joint_id].upper_limit_CNT)
  {
    limited_position = joints_[joint_id].upper_limit_CNT;
    limited          = true;
  }
  else if (target_position < joints_[joint_id].lower_limit_CNT)
  {
    limited_position = joints_[joint_id].lower_limit_CNT;
    limited          = true;
  }

  // bool status_check = statusWords_.at(joint_id) == 0x250 || statusWords_.at(joint_id) == 0x000;  // zhang fan
  if (limited && joints_[joint_id].is_enabled)
  {
    spdlog::warn("内部检测:关节 {} 目标位置 {} 超出限位范围，限制为 {}", joint_id, target_position, limited_position);
  }

  return limited_position;
}

bool JointManager::saveZeroPosition()
{
  for (size_t i = 0; i < NUM_OF_JOINTS; ++i)
  {
    if (joints_[i].params.encode_type == EncodeType::SELF_SINGLE)
    {
      joints_[i].zero_position_CNT = *joints_[i].data.position_actual_value;

      // 对于多圈编码器: 角度转脉冲 = (角度 / 360°) * 每圈脉冲数
      joints_[i].lower_limit_CNT =
          static_cast<int32_t>(joints_[i].zero_position_CNT +
                               (joints_[i].params.lower_limit_deg / FULL_CIRCLE_DEG) * joints_[i].roundNum_CNT);
      joints_[i].upper_limit_CNT =
          static_cast<int32_t>(joints_[i].zero_position_CNT +
                               (joints_[i].params.upper_limit_deg / FULL_CIRCLE_DEG) * joints_[i].roundNum_CNT);
    }
    else
    {
      spdlog::warn("only self single encoder could use this func");
      return false;
    }
  }

  spdlog::info("JointManager::saveZeroPosition() OK");
  setIsZeroPositionSaved(true);
  return true;
}