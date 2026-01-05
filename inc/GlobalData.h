// GlobalData.h
#ifndef GLOBAL_DATA_H
#define GLOBAL_DATA_H

#include <Eigen/Dense>
#include <array>
#include <atomic>
#include <deque>
#include <memory>
#include <mutex>

#include "basic_struct.h"
#include "communication/MotionProtocol.h"
#include "device/device.h"
#include "spdlog/spdlog.h"
#include "controller/controller_data.h"
// 前向声明
class HumanoidRobot;
class CalculateClass;
class MainWindow;
class master_window;

constexpr int HIGH_FREQ_BUF_SIZE = 2;

class GlobalData {
 public:
  // 单例访问点
  static GlobalData &getInstance();

  // 禁止拷贝和赋值
  GlobalData(const GlobalData &)            = delete;
  GlobalData &operator=(const GlobalData &) = delete;

  // 初始化方法
  bool initialize();
  void shutdown();

  // 数据区访问接口
  // 高频数据区 (1000Hz) - 不使用互斥锁以保证实时性能
  struct HighFreqData {
    double targetPositions[NUM_OF_JOINTS];     // 目标位置
    double targetVelocity[NUM_OF_JOINTS];      // 目标速度
    double targetAcceleration[NUM_OF_JOINTS];  // 目标加速度
    double timestamp;                          // 时间戳

    std::chrono::steady_clock::time_point start_time;

    std::array<double, NUM_OF_JOINTS> target_pos_rad;
    std::array<double, NUM_OF_JOINTS> target_vel_rad;
    std::array<double, NUM_OF_JOINTS> target_acc_rad;

    std::atomic<uint32_t> sequenceId{0};  // 数据序列号
    std::atomic<bool> dataReady{false};   // 数据就绪标志

    // 线程安全的更新方法
    void updateData(const double positions[NUM_OF_JOINTS], const double velocities[NUM_OF_JOINTS],
                    const double accelerations[NUM_OF_JOINTS], double time)
    {
      for (int i = 0; i < NUM_OF_JOINTS; ++i)
      {
        targetPositions[i]    = positions[i];
        targetVelocity[i]     = velocities[i];
        targetAcceleration[i] = accelerations[i];
      }
      timestamp = time;
      sequenceId.fetch_add(1);  // 序列号递增
      dataReady.store(true);    // 标记数据有效
    }

    // 线程安全的读取方法
    bool getData(double positions[NUM_OF_JOINTS], double velocities[NUM_OF_JOINTS], double accelerations[NUM_OF_JOINTS],
                 double &time, uint32_t &lastSeqId)
    {
      if (!dataReady.load() || sequenceId.load() == lastSeqId)
        return false;

      for (int i = 0; i < NUM_OF_JOINTS; ++i)
      {
        positions[i]     = targetPositions[i];
        velocities[i]    = targetVelocity[i];
        accelerations[i] = targetAcceleration[i];
      }
      time      = timestamp;
      lastSeqId = sequenceId.load();
      return true;
    }
  } high_freq;

  // 中频数据区 (10Hz) - 使用互斥锁保证线程安全
  struct MidFreqData {
    mutable std::mutex mid_mutex;  // 可变互斥锁，允许在const方法中使用

    struct JointDataDisplay {
      int slave_id                     = 0;
      uint16_t error_code              = 0;
      uint16_t control_word            = 0;  // 控制字
      uint16_t status_word             = 0;  // 状态字
      int8_t m_mode                    = 0;  // 运行模式
      int8_t mode_of_operation_display = 0;  // 当前模式

      int32_t target_position          = 0;  // 目标位置
      int32_t position_actual_value    = 0;  // 实际位置
      double position_actual_value_deg = 0;  // 实际角度

      int32_t target_velocity       = 0;  // 目标速度
      int32_t velocity_actual_value = 0;  // 实际速度

      int32_t target_torque       = 0;  // 目标转矩
      int32_t torque_actual_value = 0;  // 实际转矩
      int16_t torque_motor_value  = 0;

      uint16_t brake_ctrl = 0;  // 抱闸状态

      // float actual_velocity_rad_s = 0.0f; // 实际速度（弧度/秒）
      // float actual_position_rad = 0.0f;   // 实际位置（弧度）

      // 构造函数
      JointDataDisplay() = default;

      // 从 JointModule 复制数据的构造函数
      JointDataDisplay(const Joint &jointModule)
      {
        if (jointModule.getSlaveId())
          slave_id = jointModule.getSlaveId();
        if (jointModule.getActualDeg())
          position_actual_value_deg = jointModule.getActualDeg();

        if (jointModule.data.mode_of_operation)
          m_mode = *jointModule.data.mode_of_operation;

        if (jointModule.data.control_word)
          control_word = *jointModule.data.control_word;
        if (jointModule.data.error_code)
          error_code = *jointModule.data.error_code;
        if (jointModule.data.status_word)
          status_word = *jointModule.data.status_word;
        if (jointModule.data.mode_of_operation)
          m_mode = *jointModule.data.mode_of_operation;

        if (jointModule.data.target_position)
          target_position = *jointModule.data.target_position;
        if (jointModule.data.target_velocity)
          target_velocity = *jointModule.data.target_velocity;
        if (jointModule.data.target_torque)
          target_torque = *jointModule.data.target_torque;

        if (jointModule.data.target_velocity)
          target_velocity = *jointModule.data.target_velocity;
        if (jointModule.data.target_torque)
          target_torque = *jointModule.data.target_torque;

        if (jointModule.data.position_actual_value)
          position_actual_value = *jointModule.data.position_actual_value;
        if (jointModule.data.velocity_actual_value)
          velocity_actual_value = *jointModule.data.velocity_actual_value;

        if (jointModule.data.torque_actual_value)
          torque_actual_value = *jointModule.data.torque_actual_value;

        if (jointModule.data.torque_motor_value)
          torque_motor_value = *jointModule.data.torque_motor_value;

        // 添加新的MotorDatagram成员处理
        if (jointModule.data.brake_ctrl)
          brake_ctrl = *jointModule.data.brake_ctrl;

        if (jointModule.data.torque_motor_value)
          torque_motor_value = *jointModule.data.torque_motor_value;

        // 添加新的MotorDatagram成员处理
        if (jointModule.data.brake_ctrl)
          brake_ctrl = *jointModule.data.brake_ctrl;
      }
    };

    // 存储所有关节显示数据的数组
    std::array<JointDataDisplay, NUM_OF_JOINTS> joint_data_display;

    // 批量更新所有关节数据
    void updateAllJointData(const std::array<JointDataDisplay, NUM_OF_JOINTS> &data)
    {
      std::lock_guard<std::mutex> lock(mid_mutex);
      joint_data_display = data;
    }

    // 获取所有关节数据（用于界面显示）
    std::array<JointDataDisplay, NUM_OF_JOINTS> getAllJointData() const
    {
      std::lock_guard<std::mutex> lock(mid_mutex);
      return joint_data_display;
    }

    // 更新单个关节数据
    void updateJointData(int index, const JointDataDisplay &data)
    {
      std::lock_guard<std::mutex> lock(mid_mutex);
      if (index >= 0 && index < NUM_OF_JOINTS)
      {
        joint_data_display[index] = data;
      }
    }

    // 获取单个关节数据
    JointDataDisplay getJointData(int index) const
    {
      std::lock_guard<std::mutex> lock(mid_mutex);
      if (index >= 0 && index < NUM_OF_JOINTS)
      {
        return joint_data_display[index];
      }
      return JointDataDisplay{};
    }

  } mid_freq;

  // 低频数据区 (<1Hz) - 尽可能使用原子操作
  struct LowFreqData {
    mutable std::mutex low_mutex;  // 低频互斥锁

    std::atomic<OP_MODE> m_mode{CSP_Mode};                                   // 运行模式
    std::array<std::atomic<int32_t>, NUM_OF_JOINTS> slider_target_position;  // 滑块目标位置
    std::array<std::atomic<bool>, NUM_OF_JOINTS> slider_position_updated;    // 滑块位置更新状态
    std::array<bool, NUM_OF_JOINTS> joint_control_status;

    std::atomic<EnableState> m_enable_state{EnableState::DISABLED};  // 使能状态

    std::atomic<double> m_speedFactor{1.0};  // 动捕调速系数

    std::atomic<bool> m_startProc_offline{false};
    std::atomic<bool> m_startProc_online{false};
    // 正弦波测试控制相关
    std::atomic<bool> m_sinusoidalTestEnabled{false};  // 正弦波测试启用标志
    std::atomic<int> m_sinusoidalTestJointId{0};       // 正弦波测试关节ID
    std::atomic<double> m_sinusoidalAmplitude{0.5};    // 正弦波幅度
    std::atomic<double> m_sinusoidalFrequency{0.2};    // 正弦波频率

    // 正弦波测试控制相关
    std::atomic<bool> m_torqueTestEnabled{false};                  // 正弦波测试启用标志
    std::array<std::atomic<double>, NUM_OF_JOINTS> m_torqueValue;  // 正弦波幅度

    // 正弦波测试控制函数
    bool isSinusoidalTestEnabled() const { return m_sinusoidalTestEnabled.load(); }

    void setSinusoidalTestEnabled(bool enabled) { m_sinusoidalTestEnabled.store(enabled); }

    int getSinusoidalTestJointId() const { return m_sinusoidalTestJointId.load(); }

    void setSinusoidalTestJointId(int jointId)
    {
      if (jointId >= 0 && jointId < NUM_OF_JOINTS)
      {
        m_sinusoidalTestJointId.store(jointId);
      }
    }

    double getSinusoidalAmplitude() const { return m_sinusoidalAmplitude.load(); }

    void setSinusoidalAmplitude(double amplitude) { m_sinusoidalAmplitude.store(amplitude); }

    double getSinusoidalFrequency() const { return m_sinusoidalFrequency.load(); }

    void setSinusoidalFrequency(double frequency) { m_sinusoidalFrequency.store(frequency); }

    // 回零相关标志位
    std::atomic<bool> m_returnToZeroRequested{false};   // 回零请求标志
    std::atomic<bool> m_returnToZeroInProgress{false};  // 回零进行中标志

    std::atomic<int> m_handPose{0};

    std::atomic<int> m_returnToZeroCycleCounter;
    void resetReturnToZeroCounter() { m_returnToZeroCycleCounter.store(0); }

    int getReturnToZeroCycleCount() const { return m_returnToZeroCycleCounter.load(); }

    void incrementReturnToZeroCounter() { m_returnToZeroCycleCounter.fetch_add(1); }

    std::array<std::atomic<int32_t>, NUM_OF_JOINTS> m_OriginalPositions;

    // 添加相关函数声明
    void setOriginnalPosition(int jointId, int32_t position)
    {
      if (jointId >= 0 && jointId < NUM_OF_JOINTS)
      {
        m_OriginalPositions[jointId].store(position);
      }
    }

    int32_t getOriginnalPosition(int jointId) const
    {
      if (jointId >= 0 && jointId < NUM_OF_JOINTS)
      {
        return m_OriginalPositions[jointId].load();
      }
      return 0;
    }
    // 回零相关操作函数
    void requestReturnToZero()
    {
      m_returnToZeroRequested.store(true);
      m_returnToZeroInProgress.store(true);
    }

    void resetReturnToZero()
    {
      m_returnToZeroRequested.store(false);
      m_returnToZeroInProgress.store(false);
    }

    bool isReturnToZeroRequested() const { return m_returnToZeroRequested.load(); }

    bool isReturnToZeroInProgress() const { return m_returnToZeroInProgress.load(); }

    void setReturnToZeroCompleted() { m_returnToZeroInProgress.store(false); }

    // 关节参数存储
    struct JointParamsData {
      std::array<std::atomic<int>, NUM_OF_JOINTS> offset;
      std::array<std::atomic<int>, NUM_OF_JOINTS> ratio;
      std::array<std::atomic<bool>, NUM_OF_JOINTS> round_flag;

      JointParamsData()
      {
        for (auto &o : offset)
          o.store(0);
        for (auto &r : ratio)
          r.store(1);
        for (auto &rf : round_flag)
          rf.store(true);
      }
    };

    JointParamsData m_joint_params;

    // 关节参数操作函数
    void setJointParam(int index, int offset, int ratio, bool round_flag)
    {
      if (index >= 0 && index < NUM_OF_JOINTS)
      {
        m_joint_params.offset[index].store(offset);
        m_joint_params.ratio[index].store(ratio);
        m_joint_params.round_flag[index].store(round_flag);
      }
    }

    int getJointOffset(int index) const
    {
      if (index >= 0 && index < NUM_OF_JOINTS)
      {
        return m_joint_params.offset[index].load();
      }
      return 0;
    }

    int getJointRatio(int index) const
    {
      if (index >= 0 && index < NUM_OF_JOINTS)
      {
        return m_joint_params.ratio[index].load();
      }
      return 1;
    }

    bool getJointRoundFlag(int index) const
    {
      if (index >= 0 && index < NUM_OF_JOINTS)
      {
        return m_joint_params.round_flag[index].load();
      }
      return true;
    }

    // 滑块数据的构造函数，用于正确初始化原子数组
    struct SliderData {
      std::array<std::atomic<int32_t>, NUM_OF_JOINTS> slider_target_position;
      std::array<std::atomic<bool>, NUM_OF_JOINTS> slider_position_updated;

      SliderData()
      {
        for (auto &pos : slider_target_position)
        {
          pos.store(0);
        }
        for (auto &updated : slider_position_updated)
        {
          updated.store(false);
        }
      }
    };

    SliderData m_slider_data;

    void setSliderTargetPosition(int motor_index, int32_t position)
    {
      if (motor_index >= 0 && motor_index < NUM_OF_JOINTS)
      {
        slider_target_position[motor_index].store(position);
        slider_position_updated[motor_index].store(true);
      }
    }

    bool getSliderPositionUpdatedStatus(int index) const
    {
      if (index >= 0 && index < NUM_OF_JOINTS)
      {
        return slider_position_updated[index].load();
      }
      return false;
    }
    int32_t getSliderTargetPosition(int index) const
    {
      if (index >= 0 && index < NUM_OF_JOINTS)
      {
        return slider_target_position[index].load();
      }
      return 0;  // Return a default value when index is out of range
    }
    void setSliderPositionUpdatedStatus(int index, bool status)
    {
      if (index >= 0 && index < NUM_OF_JOINTS)
      {
        slider_position_updated[index].store(status);
      }
    }

    // 设置使能状态表
    void setEnableState(EnableState state) { m_enable_state.store(state); }

    EnableState getEnableState() const { return m_enable_state.load(); }

    // 添加回原触发标志
    std::atomic<bool> m_homeing_trig{false};

    // 回原触发操作函数
    void setHomingTrigger(bool trig) { m_homeing_trig.store(trig); }
    bool isHomingTriggered() const { return m_homeing_trig.load(); }
    void resetHomingTrigger() { m_homeing_trig.store(false); }
  } low_freq;

  // 定义简单的枚举对应 UI 的 RadioButton
  enum FilterTypeUI { FILTER_UI_NONE = 0, FILTER_UI_LOW_PASS = 1, FILTER_UI_ONE_EURO = 2 };

  struct FilterParams {
    // 使用 atomic 保证 UI 线程写、计算线程读的安全性
    std::atomic<int> type{FILTER_UI_LOW_PASS};  // 默认低通
    std::atomic<double> min_cutoff{5.0};        // 默认截止频率
    std::atomic<double> beta{0.0};              // 默认 Beta
  } filter_params;

  // 线程安全的数据访问方法
  HighFreqData &getHighFreqData() { return high_freq_; }
  MidFreqData &getMidFreqData() { return mid_freq_; }
  LowFreqData &getLowFreqData() { return low_freq_; }

  // 状态查询
  bool isInitialized() const { return initialized_; }

  // 新增功能：数据版本管理
  uint64_t getDataVersion() const { return data_version_.load(); }
  void incrementDataVersion() { data_version_++; }

  // 新增功能：数据校验
  bool validateDataConsistency() const;

 private:
  // =========================================================
  // 1. Body 数据区域 (Buffer 模式，用于插值)
  // =========================================================
  struct BodyInternalFrame {
    double timestamp;
    Eigen::VectorXd joints;  // 存储拼接后的所有身体关节
  };

  std::mutex bodyMutex;  // 【专用锁】只负责 Body
  std::deque<BodyInternalFrame> bodyBuffer;
  const size_t MAX_BODY_BUFFER_SIZE = 1000;

  // =========================================================
  // 2. Hand 数据区域 (Snapshot 模式，用于实时控制)
  // =========================================================
  struct HandInternalFrame {
    // Hand 不需要 Timestamp 做插值，只需要最新的值
    // 如果需要调试，可以加 timestamp
    Eigen::VectorXd leftHandJoints;
    Eigen::VectorXd rightHandJoints;
  };

  std::mutex handMutex;  // 【专用锁】只负责 Hand
  HandInternalFrame latestHandFrame;
  uint32_t currentHandSeqId = 0;
  bool hasReceivedHandData  = false;

 public:
  // =========================================================
  // 生产者：写入数据
  // =========================================================

  // 处理 Body 数据包 (拼接 -> Buffer)
  void pushBodyData(const MotionNetPacket_body &packet)
  {
    // 1. 数据转换（耗时操作放在锁外，如果可能。但在Eigen赋值时通常很快，放在锁内也行）
    // 为了绝对安全，我们在锁内操作
    std::lock_guard<std::mutex> lock(bodyMutex);

    BodyInternalFrame frame;
    frame.timestamp = packet.header.timestamp;

    // 初始化向量大小
    frame.joints.resize(BODY_JOINTS_NUM);

    // 拼接逻辑 (根据你的实际关节 ID 映射来写)
    int idx          = 0;
    auto copyToEigen = [&](const double *src, int count) {
      for (int i = 0; i < count; ++i)
      {
        if (idx < BODY_JOINTS_NUM)
          frame.joints(idx++) = src[i];
      }
    };

    copyToEigen(packet.body.rightArm, ARM_JOINT_NUM);
    copyToEigen(packet.body.leftArm, ARM_JOINT_NUM);
    copyToEigen(packet.body.neck, NECK_JOINT_NUM);
    copyToEigen(packet.body.torso, TORSO_JOINT_NUM);
    copyToEigen(packet.body.chassisWheel, CHASSIS_WHEEL_NUM);

    // 存入 Buffer
    bodyBuffer.push_back(frame);
    if (bodyBuffer.size() > MAX_BODY_BUFFER_SIZE)
    {
      bodyBuffer.pop_front();
    }
  }

  // 处理 Hand 数据包 (更新快照)
  void pushHandData(const MotionNetPacket_hand &packet)
  {
    std::lock_guard<std::mutex> lock(handMutex);

    // Eigen::Map 直接拷贝数据，非常快
    latestHandFrame.leftHandJoints  = Eigen::Map<const Eigen::VectorXd>(packet.hands.leftHand, HAND_JOINT_NUM);
    latestHandFrame.rightHandJoints = Eigen::Map<const Eigen::VectorXd>(packet.hands.rightHand, HAND_JOINT_NUM);

    currentHandSeqId++;
    hasReceivedHandData = true;
  }

  // =========================================================
  // 消费者：读取数据
  // =========================================================

  // Body 计算线程调用：获取一批历史数据
  size_t popBodyBatchData(size_t batchSize, std::vector<double> &times, std::vector<Eigen::VectorXd> &bodyData)
  {
    std::lock_guard<std::mutex> lock(bodyMutex);

    if (bodyBuffer.size() < batchSize)
      return 0;

    for (size_t i = 0; i < batchSize; ++i)
    {
      const auto &frame = bodyBuffer.front();
      times.push_back(frame.timestamp);
      bodyData.push_back(frame.joints);
      bodyBuffer.pop_front();
    }
    return batchSize;
  }

  // Hand 实时线程调用：获取最新的一帧
  bool getNewHandData(std::array<HAND_DATA_TYPE, HAND_JOINTS_NUM> &rightHandData,
                      std::array<HAND_DATA_TYPE, HAND_JOINTS_NUM> &leftHandData, uint32_t &lastSeqId)
  {
    // 这是一个极短的锁，完全不会被 Body 的操作影响
    std::lock_guard<std::mutex> lock(handMutex);

    if (!hasReceivedHandData || currentHandSeqId == lastSeqId)
    {
      return false;
    }

    // 拷贝数据
    for (int i = 0; i < HAND_JOINTS_NUM; ++i)
    {
      // 确保没有越界
      if (i < latestHandFrame.rightHandJoints.size())
        rightHandData[i] = latestHandFrame.rightHandJoints(i);

      if (i < latestHandFrame.leftHandJoints.size())
        leftHandData[i] = latestHandFrame.leftHandJoints(i);
    }

    lastSeqId = currentHandSeqId;
    return true;
  }

  // 获取 Buffer 大小（调试用）
  size_t getBodyBufferSize()
  {
    std::lock_guard<std::mutex> lock(bodyMutex);
    return bodyBuffer.size();
  }

  // 在 GlobalData.h / .cpp 中
  void clearBodyBatchData()
  {
    std::lock_guard<std::mutex> lock(bodyMutex);  // 务必加锁

    // 清空 std::deque 或 std::queue
    bodyBuffer.clear();
  }

  /**
   * @brief 清除所有运动数据（body和hand）
   */
  void clearAllMotionData()
  {
    // 清除Body数据
    {
      std::lock_guard<std::mutex> lock(bodyMutex);
      bodyBuffer.clear();
    }

    // 清除Hand数据
    {
      std::lock_guard<std::mutex> lock(handMutex);

      // 重置hand数据帧为默认值0xFF (手部关节的默认位置)
      if (latestHandFrame.leftHandJoints.size() > 0)
        latestHandFrame.leftHandJoints.setConstant(0xFF);
      if (latestHandFrame.rightHandJoints.size() > 0)
        latestHandFrame.rightHandJoints.setConstant(0xFF);

      // 重置序列号和接收标志
      currentHandSeqId    = 0;
      hasReceivedHandData = false;
    }

    spdlog::info("GlobalData中body和hand数据缓冲区已清空");
  }

 private:
  GlobalData()  = default;  // 私有构造函数
  ~GlobalData() = default;

  // 数据成员
  HighFreqData high_freq_;
  MidFreqData mid_freq_;
  LowFreqData low_freq_;

  std::atomic<bool> initialized_{false};
  std::atomic<uint64_t> data_version_{0};

  // 新增：配置管理
  struct Config {
    bool enable_data_logging = false;
    size_t max_cache_size    = 1000;
    // 可扩展其他配置项
  } config_;
};

// 兼容现有代码的全局访问函数（可选，逐步迁移）
inline GlobalData &global_data()
{
  return GlobalData::getInstance();
}

// ******************** Zhang Fan ******************************
namespace controller {

extern ControllerData controller_data;

}  // namespace controller

#endif  // GLOBAL_DATA_H