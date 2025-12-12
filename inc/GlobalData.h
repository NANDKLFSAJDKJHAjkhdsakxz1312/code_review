// GlobalData.h
#ifndef GLOBAL_DATA_H
#define GLOBAL_DATA_H

#include <array>
#include <atomic>
#include <mutex>
#include <array>
#include <memory>
#include <Eigen/Dense>
#include <deque>
#include "communication/MotionProtocol.h"
#include "basic_struct.h"
#include "device.h"
// 前向声明
class HumanoidRobot;
class CalculateClass;
class MainWindow;
class master_window;

constexpr int HIGH_FREQ_BUF_SIZE = 2;

class GlobalData
{
public:
    // 单例访问点
    static GlobalData &getInstance();

    // 禁止拷贝和赋值
    GlobalData(const GlobalData &) = delete;
    GlobalData &operator=(const GlobalData &) = delete;

    // 初始化方法
    bool initialize();
    void shutdown();

    // 数据区访问接口
    // 高频数据区 (1000Hz) - 不使用互斥锁以保证实时性能
    struct HighFreqData
    {
        double targetPositions[NUM_OF_JOINTS];    // 目标位置
        double targetVelocity[NUM_OF_JOINTS];     // 目标速度
        double targetAcceleration[NUM_OF_JOINTS]; // 目标加速度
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
    bool getData(double positions[NUM_OF_JOINTS], double velocities[NUM_OF_JOINTS],
                 double accelerations[NUM_OF_JOINTS], double &time, uint32_t &lastSeqId)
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

      int32_t target_position       = 0;  // 目标位置
      int32_t position_actual_value = 0;  // 实际位置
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

    std::atomic<double> m_speedFactor{1.0};      // 动捕调速系数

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

  } low_freq;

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

    // 定义一个内部结构，存储解析后的数据供计算线程使用
    struct RawFrame
    {
        double timestamp;
        Eigen::VectorXd bodyJoints;
        Eigen::VectorXd leftHandJoints;
        Eigen::VectorXd rightHandJoints;
    };

private:
    std::mutex dataMutex;
    std::deque<RawFrame> rawDataBuffer;  // 原始数据接收缓冲
    const size_t MAX_BUFFER_SIZE = 1000; // 防止无限增长
public:
    // 通信线程调用此函数写入数据
    void pushRawData(const MotionNetPacket &packet)
    {
        std::lock_guard<std::mutex> lock(dataMutex);

        RawFrame frame;
        frame.timestamp = packet.header.timestamp;

        // 数据拷贝与转换 (Array -> Eigen)
        frame.bodyJoints = Eigen::Map<const Eigen::VectorXd>(packet.body.joints, BODY_JOINT_NUM);
        frame.leftHandJoints = Eigen::Map<const Eigen::VectorXd>(packet.hands.leftHand, HAND_JOINT_NUM);
        frame.rightHandJoints = Eigen::Map<const Eigen::VectorXd>(packet.hands.rightHand, HAND_JOINT_NUM);

        rawDataBuffer.push_back(frame);

        // 简单的流控：如果积压太多，丢弃最旧的
        if (rawDataBuffer.size() > MAX_BUFFER_SIZE)
        {
            rawDataBuffer.pop_front();
        }
    }

    // 计算线程调用此函数获取数据（例如一次取4帧）
    // 返回实际取到的帧数
    size_t popBatchData(size_t batchSize, std::vector<double> &times, std::vector<Eigen::VectorXd> &bodyData)
    {
        std::lock_guard<std::mutex> lock(dataMutex);

        if (rawDataBuffer.size() < batchSize)
            return 0;

        for (size_t i = 0; i < batchSize; ++i)
        {
            const auto &frame = rawDataBuffer.front();
            times.push_back(frame.timestamp);
            bodyData.push_back(frame.bodyJoints);
            // 这里也可以把手的数据 push 到另外的 vector
            rawDataBuffer.pop_front();
        }
        return batchSize;
    }

    // 获取当前缓冲大小
    size_t getBufferSize()
    {
        std::lock_guard<std::mutex> lock(dataMutex);
        return rawDataBuffer.size();
    }

private:
    GlobalData() = default; // 私有构造函数
    ~GlobalData() = default;

    // 数据成员
    HighFreqData high_freq_;
    MidFreqData mid_freq_;
    LowFreqData low_freq_;

    std::atomic<bool> initialized_{false};
    std::atomic<uint64_t> data_version_{0};

    // 新增：配置管理
    struct Config
    {
        bool enable_data_logging = false;
        size_t max_cache_size = 1000;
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
struct ControllerData {
  std::array<std::atomic<double>, NUM_OF_JOINTS> q_zero;
  std::array<std::atomic<double>, NUM_OF_JOINTS> q_save;

  std::atomic<bool> zero_force_drag_enable;
  std::atomic<bool> cst_test_enable;
  std::atomic<bool> tau_g_enable;
  std::atomic<bool> tau_f_enable;
  std::atomic<bool> impedance_enable;
  std::atomic<int> cst_enable_status_{0};

  std::array<std::atomic<double>, 7> tau_impedance;

  struct RealtimeData {
    bool has_data     = false;
    long long time_ms = 0;

    std::array<double, NUM_OF_JOINTS> q;
    std::array<double, NUM_OF_JOINTS> dq;
    // std::array<double, 7> ddq;
    std::array<double, NUM_OF_JOINTS> tau;
    std::array<double, NUM_OF_JOINTS> tau_motor;

    std::array<double, 16> O_T_EE;
  };

  std::array<RealtimeData, 2> data_buffers;
  std::atomic<int> current_data_buffer = 0;

  struct ControlCmd {
    std::array<double, NUM_OF_JOINTS> tau_cmd;
    std::array<double, NUM_OF_JOINTS> q_d;
  };

  std::array<ControlCmd, 2> control_cmd;
  std::atomic<int> current_control_cmd;
};

extern ControllerData controller_data;

}  // namespace controller

#endif  // GLOBAL_DATA_H