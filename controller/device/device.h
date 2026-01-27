#ifndef DEVICE_H
#define DEVICE_H

#include <cstdint>

#include "ecmaster/ec_sdo_api.h"  // 引用你提供的库接口

// 抽象设备基类
class Device {
 public:
  Device(int id = -1, int slave_id = -1) : id_(id), slave_id_(slave_id), is_valid_(false), alias_(0) {}

  virtual ~Device() = default;

  // 纯虚函数，子类必须实现(暂时没想到有什么共性且必须实现的，可能在device_manager里面需要有)

  // virtual void initialize() = 0;
  // virtual void update() = 0;
  // virtual void control() = 0;

  // Getters
  int getId() const { return id_; }
  int getSlaveId() const { return slave_id_; }
  bool isValid() const { return is_valid_; }
  int getAlias() const { return alias_; }
  void setValid(bool status) { is_valid_ = status; }

  // protected: // TODO
  int id_;
  int slave_id_;
  bool is_valid_;
  int alias_;
};

// 关节品牌枚举
enum class JointBrand { SELF = 0, TI5 = 1 };
enum class EncodeType { DUAL = 0, SINGLE = 1, SELF_SINGLE = 2 };
// 关节参数结构
struct JointParam {
  bool round_flag;
  double upper_limit_deg;
  double lower_limit_deg;
  double zero_position_deg;

  int8_t bits;
  int8_t ratio;
  EncodeType encode_type;

  JointParam()
      : zero_position_deg(0.0),
        ratio(1),
        round_flag(false),
        upper_limit_deg(360),
        lower_limit_deg(-360),
        encode_type(EncodeType::DUAL),
        bits(16)
  {}
};

// 电机数据报文
struct MotorDatagram {
  volatile uint16_t *control_word                  = nullptr;
  volatile const uint16_t *error_code              = nullptr;
  volatile const uint16_t *status_word             = nullptr;
  volatile int8_t *mode_of_operation               = nullptr;
  volatile const int8_t *mode_of_operation_display = nullptr;

  volatile int32_t *target_position = nullptr;
  volatile int32_t *target_velocity = nullptr;
  volatile int16_t *target_torque   = nullptr;

  volatile const int32_t *position_actual_value = nullptr;
  volatile const int32_t *velocity_actual_value = nullptr;
  volatile const int16_t *torque_actual_value   = nullptr;
  volatile const int16_t *torque_motor_value    = nullptr;

  volatile uint16_t *brake_ctrl = nullptr;

};
struct SdoHandles {
  EcApi::Sdo<uint32_t> error_code;
  EcApi::Sdo<uint16_t> control_word;
  EcApi::Sdo<uint16_t> status_word;
  EcApi::Sdo<int8_t> mode_of_operation;
  EcApi::Sdo<int8_t> mode_of_operation_display;
  EcApi::Sdo<int32_t> target_position;
  EcApi::Sdo<uint16_t> max_torque;
  EcApi::Sdo<uint8_t> homing_method;
  
};

// 关节类
class Joint : public Device {
 public:
  int sub_id;          // 在该从站下的子ID
  int card_slave_id;   // 电机控制卡的slaveID
  int16_t brake_addr;  // 刹车PDO在控制卡的地址
  int16_t torque_addr;

  JointBrand brand;  // 关节品牌
  JointParam params;
  MotorDatagram data;
  SdoHandles sdo;

  int32_t roundNum_CNT;
  int32_t upper_limit_CNT;
  int32_t lower_limit_CNT;
  int32_t zero_position_CNT;

  bool is_enabled;

  Joint(int id = -1, int slave_id = -1)
      : Device(id, slave_id),
        sub_id(-1),
        card_slave_id(-1),
        brake_addr(-1),
        brand(JointBrand::SELF),
        params(),
        data(),
        sdo(),
        is_enabled(false)
  {}

  double getActualDeg() const
  {
    // 检查指针有效性
    if (!data.position_actual_value)
    {
      return 0.0;
    }
    return static_cast<double>(*data.position_actual_value) / roundNum_CNT * 360.0;
  }

  // void initialize() override {
  //     // 初始化关节逻辑
  // }

  // void update() override {
  //     // 更新关节状态逻辑
  // }

  // void control() override {
  //     // 控制关节逻辑
  // }
};

// 手部数据报文
struct HandDatagram {
  volatile uint8_t *control_word = nullptr;
  volatile uint8_t *can_status   = nullptr;

  volatile uint8_t *jointActualPosition1 = nullptr;

  volatile uint8_t *jointTargetPosition1 = nullptr;
  volatile uint8_t *jointTargetPosition2 = nullptr;
  volatile uint8_t *jointTargetPosition3 = nullptr;
  volatile uint8_t *jointTargetPosition4 = nullptr;
  volatile uint8_t *jointTargetPosition5 = nullptr;
  volatile uint8_t *jointTargetPosition6 = nullptr;
  volatile uint8_t *jointTargetPosition7 = nullptr;

  volatile uint8_t *jointTorqueLimit1 = nullptr;
  volatile uint8_t *jointTorqueLimit2 = nullptr;
  volatile uint8_t *jointTorqueLimit3 = nullptr;
  volatile uint8_t *jointTorqueLimit4 = nullptr;
  volatile uint8_t *jointTorqueLimit5 = nullptr;
  volatile uint8_t *jointTorqueLimit6 = nullptr;
  volatile uint8_t *jointTorqueLimit7 = nullptr;

  volatile uint8_t *jointVelocitySetting1 = nullptr;
  volatile uint8_t *jointVelocitySetting2 = nullptr;
  volatile uint8_t *jointVelocitySetting3 = nullptr;
  volatile uint8_t *jointVelocitySetting4 = nullptr;
  volatile uint8_t *jointVelocitySetting5 = nullptr;
  volatile uint8_t *jointVelocitySetting6 = nullptr;
  volatile uint8_t *jointVelocitySetting7 = nullptr;
};

// 手部类
class Hand : public Device {
 public:
  HandDatagram data;

  Hand(int id = -1, int slave_id = -1) : Device(id, slave_id), data() {}

  // void initialize() override {
  //     // 初始化手部逻辑
  // }

  // void update() override {
  //     // 更新手部状态逻辑
  // }

  // void control() override {
  //     // 控制手部逻辑
  // }
};

#endif  // DEVICE_H