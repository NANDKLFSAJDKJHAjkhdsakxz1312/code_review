#include "humanoidrobot.h"
#include <csignal>
#include <QDebug>
#include <iomanip>
#include <QThread>

// 全局静态指针，用于信号处理函数访问任务对象
static ecat::task *task_ptr = nullptr;
static GlobalData *global_data_ptr = nullptr;
// In implementation file
static void stop(int sig)
{
    std::signal(sig, SIG_DFL);
    if (task_ptr)
    {
        if (global_data_ptr)
        {
            // 获取当前使能状态
            EnableState currentState = global_data_ptr->low_freq.getEnableState();
            if (currentState == EnableState::ENABLED || currentState == EnableState::ENABLING)
            {
                // 若当前已使能，设置为去使能状态
                global_data_ptr->low_freq.setEnableState(EnableState::DISABLING);
            }
        }

        // 使用异步信号安全的睡眠函数等待100ms, 等待状态机响应
        struct timespec ts;
        ts.tv_sec = 0;
        ts.tv_nsec = 100000000L; // 100ms
        nanosleep(&ts, NULL);

        task_ptr->break_();
        task_ptr->wait();
        task_ptr->release(); // 释放主站资源
        task_ptr = nullptr;

        spdlog::info("EtherCAT主站任务已停止, 信号: {}", sig);
    }
    else
    {
        spdlog::warn("无法停止任务: taskPtr指针为空, 信号: {}", sig);
    }

    // 对于崩溃信号，记录错误并退出
    if (sig == SIGSEGV || sig == SIGABRT || sig == SIGFPE || sig == SIGBUS || sig == SIGILL)
    {
        spdlog::critical("程序因信号 {} 崩溃，已执行清理操作", sig);
        // 重新发送信号以确保程序终止
        std::raise(sig);
    }
}
HumanoidRobot::HumanoidRobot() : m_globalData(global_data_instance)
{
    lockMemoryForRealtime();
    global_data_ptr = &m_globalData;
    spdlog::info("starting_init_myrobot");
}

HumanoidRobot::~HumanoidRobot()
{
    // 先尝试移除可能存在的日志器
    try
    {
        auto logger = spdlog::get("ecat-task01");
        if (logger)
        {
            spdlog::drop("ecat-task01"); // 从注册表中移除日志器
        }
    }
    catch (const std::exception &e)
    {
        spdlog::warn("Failed to remove logger: {}", e.what());
    }

    // 然后再删除主任务对象
    delete mainTask;
    mainTask = nullptr;
    task_ptr = nullptr; // 同时清空全局指针
}
bool HumanoidRobot::init_jointmanager(const std::string &configPath)
{
    bool result = jointManager_.loadFromYaml(configPath);

    if (result)
    {
        // 加载成功后打印调试信息
        jointManager_.debugJointStatus();
    }

    return result;
}

void HumanoidRobot::taskInfo_Set(const TaskInitParams &args)
{
    // 注册信号处理函数，用于停止主站
    std::signal(SIGINT, &stop);  // 终端中断符
    std::signal(SIGTERM, &stop); // 终止
    std::signal(SIGSEGV, &stop); // 无效内存访问
    std::signal(SIGABRT, &stop); // 异常终止
    std::signal(SIGFPE, &stop);  // 算数异常
    std::signal(SIGBUS, &stop);  // BUS异常
    std::signal(SIGILL, &stop);  // 非法硬件指令
    // 初始化qiuniu相关组件（看不见内部，暂时无法作出说明）
    qiuniu_init();

    // 创建主任务对象并设置任务指针
    // TaskInitParams *args = (TaskInitParams *)args;
    mainTask = new ecat::task(args.master_id);
    task_ptr = mainTask;

    // 设置CPU亲和性，将任务绑定到指定CPU核心
    cpu_set_t cpus;
    CPU_ZERO(&cpus);
    CPU_SET(args.affinity, &cpus);
    mainTask->cpu_affinity(&cpus, sizeof(cpus));

    // 设置任务优先级
    mainTask->priority(args.priority);

    // 加载ENI配置文件并设置循环周期
    int64_t cycle_time = args.cycle_time; // 创建非const副本

    mainTask->load_eni(args.eni_file, cycle_time);
    spdlog::info("set_task_info!!! affinity: {}, priority: {}, cycle_time: {}", args.affinity, args.priority, args.cycle_time);
}

void HumanoidRobot::taskConfigCallback_set()
{
    spdlog::info("set_config_callback!!!");

    // 注册Config回调
    mainTask->set_config_callback(
        [this]()
        {
            jointManager_.forEachJoint([&](JointModule &joint, size_t index)
                                       {
                                           spdlog::info("为关节: {}-从站 ID: {} 注册 PDO", joint.joint_id, joint.slave_id);

                                           if (joint.slave_id < 0)
                                           {
                                               spdlog::error("关节 {} 具有无效的从站 ID: {}", joint.joint_id, joint.slave_id);
                                               return;
                                           }
                                           if (!joint.isValid)
                                           {
                                               spdlog::error("关节 {} 无效", joint.joint_id);
                                               return;
                                           }

                                           bool success = true;

                                           // 计算PDO地址偏移量，使用uint32_t避免溢出
                                           uint32_t pdo_offset = static_cast<uint32_t>(joint.sub_id) * 0x800;

                                           success &= mainTask->try_register_pdo_entry(joint.data.control_word, joint.slave_id,
                                                                                       {static_cast<uint16_t>(0x6040 + pdo_offset), 0});
                                           success &= mainTask->try_register_pdo_entry(joint.data.error_code, joint.slave_id,
                                                                                       {static_cast<uint16_t>(0x603F + pdo_offset), 0});
                                           success &= mainTask->try_register_pdo_entry(joint.data.status_word, joint.slave_id,
                                                                                       {static_cast<uint16_t>(0x6041 + pdo_offset), 0});
                                           success &= mainTask->try_register_pdo_entry(joint.data.mode_of_operation, joint.slave_id,
                                                                                       {static_cast<uint16_t>(0x6060 + pdo_offset), 0});

                                           success &= mainTask->try_register_pdo_entry(joint.data.target_position, joint.slave_id,
                                                                                       {static_cast<ecat::pdo_index_type>(0x607a + pdo_offset), 0}); // int32_t 地址需完整计算
                                           success &= mainTask->try_register_pdo_entry(joint.data.target_velocity, joint.slave_id,
                                                                                       {static_cast<ecat::pdo_index_type>(0x60FF + pdo_offset), 0});
                                           success &= mainTask->try_register_pdo_entry(joint.data.target_torque, joint.slave_id,
                                                                                       {static_cast<ecat::pdo_index_type>(0x6071 + pdo_offset), 0});

                                           success &= mainTask->try_register_pdo_entry(joint.data.position_actual_value, joint.slave_id,
                                                                                       {static_cast<ecat::pdo_index_type>(0x6064 + pdo_offset), 0});
                                           success &= mainTask->try_register_pdo_entry(joint.data.velocity_actual_value, joint.slave_id,
                                                                                       {static_cast<ecat::pdo_index_type>(0x606C + pdo_offset), 0});
                                           success &= mainTask->try_register_pdo_entry(joint.data.torque_actual_value, joint.card_slave_id,
                                                                                       {static_cast<ecat::pdo_index_type>(joint.torque_addr), 0});
                                           spdlog::info("torque_addr PDO for : 0x{:04x}", joint.torque_addr);

                                           success &= mainTask->try_register_pdo_entry(joint.data.torque_motor_value, joint.slave_id,
                                                                                       {static_cast<uint16_t>(0x6077 + pdo_offset), 0});

                                           success &= mainTask->try_register_pdo_entry(joint.data.brake_ctrl, joint.card_slave_id,
                                                                                       {static_cast<uint16_t>(joint.brake_addr), 0});
                                           spdlog::info("brake_addr PDO for : 0x{:04x}", joint.brake_addr);

                                           // 根据需要进行增加，从站支持的所有pdo可以在主站启动后，用相关命令行命令查看

                                           if (!success)
                                           {
                                               spdlog::error("PDO注册失败 for 关节: {}-从站 ID: {}", joint.joint_id, joint.slave_id);
                                           }
                                           else
                                           {
                                               spdlog::info("PDO注册成功 for 关节: {}-从站 ID: {}", joint.joint_id, joint.slave_id);
                                           } });

            // 更新关节参数到共享数据区,
            updateJointParamsToGlobal();
        });
}

void HumanoidRobot::taskReceiveCallback_set()
{
    spdlog::info("set_receive_callback!!!");
    static int stopSig_count = 0;
    // 读取状态字状态，如果有错误码，则打印，并进行急停
    mainTask->set_receive_callback(
        [this]()
        {
            handleEnableSequence();

            updateAllJointDataToGlobal();

            handlePositionCheck();

            updateControllerData();
        });
}

void HumanoidRobot::taskCycleCallback_set()
{
    spdlog::info("set_cycle_callback!!!");

    mainTask->set_cycle_callback(
        [this]()
        {
            if (m_globalData.low_freq.getEnableState() == EnableState::ENABLED)
            {
                switch (m_globalData.low_freq.m_mode)
                {

                case CSP_Mode:
                    // 处理零点返回
                    handleReturnToZero();

                    // 处理滑条控制更新
                    handleSliderControlUpdates();

                    // 处理轨迹数据更新
                    handleTrajectoryDataUpdates();

                    break;

                case CSV_Mode:
                    // 处理正弦数据-测试
                    handleSinusoidalData();

                    runIdentifitionTraj();

                    break;

                case CST_Mode:
                    // 处理力矩数据-待开发测试
                    if (cstDefaultOutput())
                        break;

                    handleTorque();

                    runZeroForceDrag();

                    break;

                default:
                    // spdlog::info("Not_Init, wrong operation mode");
                    break;
                }
            }
        });
}

void HumanoidRobot::taskSendCallback_set()
{
    // 暂未使用
    spdlog::info("set_send_callback!!!");
    mainTask->set_send_callback(
        [this]() {

        });
}

void HumanoidRobot::taskStart()
{
    if (mainTask)
    {
        // 启动任务
        spdlog::info("EtherCAT主站任务已启动");
        // setTaskRunning(true);
        mainTask->start();
    }
    else
    {
        spdlog::error("无法启动任务: mainTask指针为空");
    }
}

void HumanoidRobot::taskInit(const TaskInitParams &args)
{
    // computethreadPreCreate();
    taskInfo_Set(args);
    taskConfigCallback_set();
    taskReceiveCallback_set();
    taskCycleCallback_set();
    taskSendCallback_set();
    taskStart();
}

void HumanoidRobot::taskStop()
{
    stop(SIGTERM);

    // if (currentDataFile.is_open()) {
    //     currentDataFile.close();
    //     spdlog::info("电流数据文件已关闭: {}", currentDataFilename);
    // }
}

/**
 * @brief 锁定内存并设置实时调度策略
 *
 * 该函数用于将进程内存锁定到物理内存中，并设置实时调度策略，
 * 以确保机器人控制的实时性和确定性。主要包含两个操作：
 * 1. 使用mlockall锁定当前和未来的内存页面，防止内存交换
 * 2. 设置SCHED_FIFO实时调度策略并提高进程优先级
 *
 * @note 该函数不接受任何参数
 * @note 该函数没有返回值
 */
void HumanoidRobot::lockMemoryForRealtime()
{
    // 锁定当前和未来的内存页面
    if (mlockall(MCL_CURRENT | MCL_FUTURE) == -1)
    {
        spdlog::warn("Failed to lock memory for real-time: {}", strerror(errno));
    }

    // 增加进程优先级
    struct sched_param param;
    param.sched_priority = 99; // 根据系统调整
    if (sched_setscheduler(0, SCHED_FIFO, &param) == -1)
    {
        spdlog::warn("Failed to set real-time scheduler: {}", strerror(errno));
    }
}

// 外部触发接口
void HumanoidRobot::resetEnableCounter()
{

    enable_sequence_index = 0;
    enable_cycle_counter = 0;

    // 重置下使能计数器
    disable_cycle_counter = 0;
    disable_attempts = 0;
}

// 下使能请求（整合急停功能）
void HumanoidRobot::requestDisable()
{
    // 立即转换到下使能状态
    // m_enable_state = EnableState::DISABLING;
    m_globalData.low_freq.setEnableState(EnableState::DISABLING);
    resetEnableCounter();
}

// 在1kHz周期任务中调用
void HumanoidRobot::handleEnableSequence()
{
    // 根据当前状态处理
    switch (m_globalData.low_freq.getEnableState())
    {
    case EnableState::DISABLING:
        // spdlog::info("---正在stop使能---");
        handleDisableProgress();
        break;
    case EnableState::ENABLING:
        // spdlog::info("---正在start使能---");
        handleEnableProgress();
        break;
    default:
        // DISABLED 和 ENABLED 状态不需要特殊处理
        break;
    }
}

void HumanoidRobot::handleEnableProgress()
{
    // 每20个周期处理一次 (50Hz)
    if (++enable_cycle_counter < 20)
        return;
    enable_cycle_counter = 0;

    uint8_t index = enable_sequence_index;

    if (index >= ENABLE_SEQUENCE.size())
    {
        m_globalData.low_freq.setEnableState(EnableState::ENABLED);

        jointManager_.setOperationWord(m_globalData.low_freq.m_mode.load());
        spdlog::info("发送操作模式: 0x{:04x}", m_globalData.low_freq.m_mode.load());
        jointManager_.forEachJoint([&](JointModule &joint, size_t index)
                                   {
            if (joint.data.brake_ctrl != nullptr) {
                *joint.data.brake_ctrl = 0x1;
                spdlog::debug("成功向关节 {} 发送抱闸释放信号", index);
            } else {
                spdlog::error("关节 {} 的 brake_ctrl 指针为空，无法解抱闸", index);
            } });

        return;
    }

    // 发送当前控制字
    jointManager_.setControlWord(ENABLE_SEQUENCE[index]);
    spdlog::debug("发送控制字: 0x{:04x}", ENABLE_SEQUENCE[index]);

    // 此处为了防止初始化完成后电机突然回到默认的目标位置0，所以要把实际位置发送到目标位置，防止跳动
    // jointManager_.forEachJoint([&](JointModule &joint, size_t index) {
    //         *joint.data.target_position = *joint.data.position_actual_value;
    //         spdlog::debug("发送目标位置: ", ENABLE_SEQUENCE[index]);
    //     });
    for (int i = 0; i < NUM_OF_JOINTS; ++i)
    {
        auto joint = jointManager_.getJointById(i);
        if (joint != nullptr)
        {
            jointManager_.setActualPosition(i, *joint->data.position_actual_value);
        }
    }
    enable_sequence_index++;
}

void HumanoidRobot::handleDisableProgress()
{
    // 每10个周期处理一次 (200Hz)
    if (++disable_cycle_counter < 5)
        return;
    disable_cycle_counter = 0;
    jointManager_.forEachJoint([&](JointModule &joint, size_t index)
                               {
            *joint.data.target_position = *joint.data.position_actual_value;
            *joint.data.brake_ctrl = 0;
            *joint.data.target_torque = 0;
            *joint.data.target_velocity = 0; });

    // 发送急停信号
    jointManager_.setControlWord(DISABLE_SELF_MODULE);

    disable_attempts++;

    // 检查是否完成5次发送
    if (disable_attempts >= 5)
    {
        m_globalData.low_freq.setEnableState(EnableState::DISABLED);
    }
}

void HumanoidRobot::handleEnableError()
{
    // 错误处理逻辑 - 转换为下使能状态
    requestDisable();
    spdlog::error("Enable sequence failed at step {%d}", enable_sequence_index.load());
}

void HumanoidRobot::updateAllJointDataToGlobal()
{
    std::array<GlobalData::MidFreqData::JointDataDisplay, NUM_OF_JOINTS> allJointData;

    // 收集所有关节数据
    for (int i = 0; i < NUM_OF_JOINTS; ++i)
    {
        const JointModule *joint = jointManager_.getJointById(i);
        if (joint)
        {
            allJointData[i] = GlobalData::MidFreqData::JointDataDisplay(*joint);
        }
    }

    // 批量更新到全局数据
    m_globalData.mid_freq.updateAllJointData(allJointData);
}

void HumanoidRobot::handleSliderControlUpdates()
{
    // 处理滑条控制更新
    for (size_t i = 0; i < NUM_OF_JOINTS; i++)
    {
        if (m_globalData.low_freq.getSliderPositionUpdatedStatus(i))
        {
            jointManager_.setTargetPosition(i, m_globalData.low_freq.getSliderTargetPosition(i));
            m_globalData.low_freq.setSliderPositionUpdatedStatus(i, false);
            spdlog::debug("滑条控制_关节{}: 目标位置: {}", i, m_globalData.low_freq.getSliderTargetPosition(i));

            // 如果在回零过程中手动操作滑条，取消回零状态
            if (m_globalData.low_freq.m_returnToZeroInProgress.load())
            {
                m_globalData.low_freq.m_returnToZeroInProgress.store(false);
                spdlog::warn("检测到手动操作，取消回零状态");
            }
        }
    }
}

void HumanoidRobot::handleTrajectoryDataUpdates()
{

    // 轨迹数据-发送 - 只进行简单的内存复制和EtherCAT通信，都是Static型
    static int32_t positions[NUM_OF_JOINTS];
    static int32_t velocities[NUM_OF_JOINTS];
    static int32_t accelerations[NUM_OF_JOINTS];
    static double timestamp;
    static uint32_t lastSeqID;

    // 传入数组头部指针，尝试获取更新数据，若没有则跳过
    if (m_globalData.high_freq.getData(positions, velocities, accelerations, timestamp, lastSeqID))
    {
        for (int i = 0; i < NUM_OF_JOINTS; ++i)
        {
            // 测量设置目标位置代码的执行时长
            auto start_time = std::chrono::high_resolution_clock::now();
            jointManager_.setTargetPosition(i, positions[i]);
            auto end_time = std::chrono::high_resolution_clock::now();

            // 计算执行时间
            auto duration = std::chrono::duration_cast<std::chrono::nanoseconds>(end_time - start_time);

            // 记录执行时间和目标位置
            spdlog::debug("关节:{}_发送目标位置: {}, 执行时长: {} 纳秒", i, positions[i], duration.count());
        }
    }

    //  // 用于计算时间差的静态变量
    // static auto last_entry_time = std::chrono::high_resolution_clock::now();
    // static long long total_time_diff = 0;
    // static int entry_count = 0;
    // static const int STAT_INTERVAL = 100; // 每100次记录一次统计信息

    // // 传入数组头部指针，尝试获取更新数据，若没有则跳过
    // if (m_globalData.high_freq.getData(positions, velocities, accelerations, timestamp, lastSeqID))
    // {
    //     // 计算时间差
    //     auto current_entry_time = std::chrono::high_resolution_clock::now();
    //     auto time_diff = std::chrono::duration_cast<std::chrono::microseconds>(current_entry_time - last_entry_time);
    //     last_entry_time = current_entry_time;

    //     // 累积统计信息
    //     total_time_diff += time_diff.count();
    //     entry_count++;

    //     // 定期输出统计信息
    //     if (entry_count % STAT_INTERVAL == 0) {
    //         double avg_time_diff = static_cast<double>(total_time_diff) / static_cast<double>(entry_count);
    //         spdlog::info("getData调用统计 - 平均时间间隔: {:.2f} 微秒, 最近间隔: {} 微秒",
    //                     avg_time_diff, time_diff.count());
    //         // 重置统计变量
    //         total_time_diff = 0;
    //         entry_count = 0;
    //     } else {
    //         spdlog::debug("距离上次getData成功的时间差: {} 微秒", time_diff.count());
    //     }

    //     for (int i = 0; i < NUM_OF_JOINTS; ++i)
    //     {
    //         // 测量设置目标位置代码的执行时长
    //         auto start_time = std::chrono::high_resolution_clock::now();
    //         jointManager_.setTargetPosition(i, positions[i]);
    //         auto end_time = std::chrono::high_resolution_clock::now();

    //         // 计算执行时间
    //         auto duration = std::chrono::duration_cast<std::chrono::nanoseconds>(end_time - start_time);

    //         // 记录执行时间和目标位置
    //         spdlog::debug("关节:{}_发送目标位置: {}, 执行时长: {} 纳秒", i, positions[i], duration.count());
    //     }
    // }
}

void HumanoidRobot::handleSinusoidalData()
{
    int joint_id = 0;
    // 检查是否选择了正弦测试
    if (!m_globalData.low_freq.m_sinusoidalTestEnabled.load())
    {
        jointManager_.setTargetVelocity_RAD(joint_id, 0);
        return;
    }

    // 获取测试参数
    double amplitude = m_globalData.low_freq.getSinusoidalAmplitude();
    double frequency = m_globalData.low_freq.getSinusoidalFrequency();

    // 获取当前时间（以秒为单位）
    static auto start_time = std::chrono::steady_clock::now();
    auto current_time = std::chrono::steady_clock::now();
    double elapsed_time = std::chrono::duration<double>(current_time - start_time).count();

    // 计算正弦波值: amplitude * sin(2*PI*frequency*time)
    double sine_value_rad_per_sec = amplitude * sin(2.0 * M_PI * frequency * elapsed_time);

    // 使用已有的setTargetVelocity函数发送速度值
    jointManager_.setTargetVelocity_RAD(joint_id, sine_value_rad_per_sec);
}

void HumanoidRobot::handlePositionCheck()
{
    jointManager_.forEachJoint([&](JointModule &joint, size_t index)
                               {
        if (joint.data.status_word == 0x0000 )
        {
            return ;
        }

        if (joint.data.position_actual_value && joint.data.target_position) {
            int32_t actual_position = *joint.data.position_actual_value;
            
            // 判断实际位置是否超出限位范围
            if (jointManager_.isPositionExceedingLimits(static_cast<int>(index), actual_position))
            {
                // 实际位置超出限位范围，将目标位置设为最近的边界值
                int32_t limited_target = jointManager_.limitTargetPosition(static_cast<int>(index), actual_position);
                *joint.data.target_position = limited_target;
                if(m_globalData.low_freq.m_enable_state.load() == EnableState::ENABLED)
                {
                    spdlog::warn("周期检测:关节 {} 实际位置 {} 超出限位范围，目标位置已设为边界值 {}",
                             index, actual_position, limited_target);
                }
                
                // // 确保其他控制值被正确设置
                // if (joint.data.brake_ctrl)
                // {
                //     *joint.data.brake_ctrl = 0;
                // }
                // if (joint.data.target_torque)
                // {
                //     *joint.data.target_torque = 0;
                // }
                // if (joint.data.target_velocity)
                // {
                //     *joint.data.target_velocity = 0;
                // }
                // 获取当前使能状态
                // EnableState currentState = global_data_ptr->low_freq.getEnableState();
                // if (currentState == EnableState::ENABLED || currentState == EnableState::ENABLING)
                // {
                //     // 若当前已使能，设置为去使能状态
                //     global_data_ptr->low_freq.setEnableState(EnableState::DISABLING);
                // }
            }
        } });
}

void HumanoidRobot::handleVelocityDataUpdates()
{
}

void HumanoidRobot::handleTorque()
{
    if (!m_globalData.low_freq.m_torqueTestEnabled.load())
    {
        return;
    }

    if (m_globalData.controller_data.zero_force_drag_enable.load())
    {
        spdlog::warn("zero_force_drag_enable!!");
        return;
    }

    auto &torque_array = m_globalData.low_freq.m_torqueValue;
    for (int i = 0; i < NUM_OF_JOINTS; ++i)
    {
        jointManager_.setTargetTorque_NM(i, torque_array.at(i).load());
    }
}
void HumanoidRobot::requestReturnToZero()
{
    // 只有在使能状态下才允许回零
    if (m_globalData.low_freq.getEnableState() != EnableState::ENABLED)
    {
        spdlog::warn("机器人未使能，无法执行回零操作");
        return;
    }

    m_globalData.low_freq.requestReturnToZero();
    spdlog::info("回零操作已请求");
}
void HumanoidRobot::handleReturnToZero()
{
    // 检查是否有回零请求
    if (m_globalData.low_freq.isReturnToZeroRequested())
    {
        // 执行回零操作初始化
        executeReturnToZero();
        // 清除请求标志
        m_globalData.low_freq.m_returnToZeroRequested.store(false);
    }

    // 如果正在进行回零操作，则逐步向零点移动
    if (m_globalData.low_freq.isReturnToZeroInProgress() &&
        !m_globalData.low_freq.isReturnToZeroRequested())
    {

        // 更新回零过程中的目标位置
        updateReturnToZeroProgress();

        // 检查回零是否完成
        if (isReturnToZeroCompleted())
        {
            m_globalData.low_freq.setReturnToZeroCompleted();
            m_globalData.low_freq.m_returnToZeroInProgress.store(false);
            spdlog::info("回零操作已完成");
        }
    }
}
void HumanoidRobot::executeReturnToZero()
{
    // 标记开始回零操作
    m_globalData.low_freq.m_returnToZeroInProgress.store(true);
    m_globalData.low_freq.resetReturnToZeroCounter(); // 重置回零计数器

    // 初始化回零过程 - 保存当前实际位置作为起始位置
    for (size_t i = 0; i < NUM_OF_JOINTS; i++)
    {
        const JointModule *joint = jointManager_.getJointById(static_cast<int>(i));
        if (joint && joint->data.position_actual_value)
        {
            int32_t actualPos = *joint->data.position_actual_value;
            // 将初始位置保存到回零目标位置变量中（作为起始位置）
            m_globalData.low_freq.setOriginnalPosition(static_cast<int>(i), actualPos);
            spdlog::debug("回零操作初始化_关节{}: 起始位置={}, 目标零点位置={}", i, actualPos, joint->jointParams.offset);
        }
    }
}

void HumanoidRobot::updateReturnToZeroProgress()
{
    static const double TOTAL_TIME = 5.0;                                      // 总共需要5秒完成回零
    static const double CYCLE_TIME = 1.0 / 125.0;                              // 125Hz的周期时间(0.008秒)
    static const int TOTAL_CYCLES = static_cast<int>(TOTAL_TIME / CYCLE_TIME); // 总周期数(625个周期)

    // 获取当前周期计数
    int currentCycle = m_globalData.low_freq.getReturnToZeroCycleCount();

    // 检查是否已完成所有周期
    if (currentCycle >= TOTAL_CYCLES)
    {
        // 确保所有关节都到达零点位置, 最后发送一次零点位置
        for (size_t i = 0; i < NUM_OF_JOINTS; i++)
        {
            const JointModule *joint = jointManager_.getJointById(static_cast<int>(i));
            if (joint)
            {
                int32_t zeroPos = joint->jointParams.offset;
                jointManager_.setTargetPosition(i, zeroPos);
            }
        }
        return;
    }

    // 计算进度比例 (使用平滑的S形曲线)
    double t = static_cast<double>(currentCycle) / static_cast<double>(TOTAL_CYCLES);
    // 使用S形曲线使运动更加平滑: s(t) = 3t² - 2t³
    double progressRatio = 3.0 * t * t - 2.0 * t * t * t;

    // 更新每个关节的目标位置
    for (size_t i = 0; i < NUM_OF_JOINTS; i++)
    {
        const JointModule *joint = jointManager_.getJointById(static_cast<int>(i));
        if (joint && joint->data.position_actual_value)
        {
            int32_t actualPos = *joint->data.position_actual_value;
            int32_t zeroPos = joint->jointParams.offset; // 零点位置

            // 获取回零操作开始时的初始位置
            int32_t initialPos = m_globalData.low_freq.getOriginnalPosition(static_cast<int>(i));

            // 计算当前位置 (线性插值)
            int32_t currentTarget = initialPos + static_cast<int32_t>((zeroPos - initialPos) * progressRatio);

            // 更新目标位置
            jointManager_.setTargetPosition(i, currentTarget);

            // spdlog::debug("回零过程_关节{}: 当前位置={}, 起始位置={}, 零点位置={}, 目标位置={}, 进度={:.1f}%",
            //              i, actualPos, initialPos, zeroPos, currentTarget, progressRatio * 100.0);
        }
    }

    // 增加周期计数器
    m_globalData.low_freq.incrementReturnToZeroCounter();
}

bool HumanoidRobot::isReturnToZeroCompleted()
{
    const int32_t tolerance = 300; // 位置容差，可根据需要调整

    // 检查是否已完成所有周期
    static const double TOTAL_TIME = 5.0;                                      // 总共需要5秒完成回零
    static const double CYCLE_TIME = 1.0 / 125.0;                              // 125Hz的周期时间(0.008秒)
    static const int TOTAL_CYCLES = static_cast<int>(TOTAL_TIME / CYCLE_TIME); // 总周期数(625个周期)

    if (m_globalData.low_freq.getReturnToZeroCycleCount() < TOTAL_CYCLES)
    {
        return false; // 还没完成所有周期
    }

    // 检查所有关节是否都到达零点位置附近
    for (size_t i = 0; i < NUM_OF_JOINTS; i++)
    {
        const JointModule *joint = jointManager_.getJointById(static_cast<int>(i));
        if (joint && joint->data.position_actual_value)
        {
            int32_t actualPos = *joint->data.position_actual_value;
            int32_t targetPos = joint->jointParams.offset;

            // 检查实际位置与目标位置的差值是否在容差范围内
            if (std::abs(actualPos - targetPos) > tolerance)
            {
                // spdlog::debug("关节 {} 未到达零点: 实际位置={}, 目标位置={}, 差值={}",
                //              i, actualPos, targetPos, std::abs(actualPos - targetPos));
                return false; // 至少有一个关节未到达零点
            }
        }
    }

    return true; // 所有关节都已到达零点附近且完成所有周期
}

void HumanoidRobot::updateJointParamsToGlobal()
{
    jointManager_.forEachJoint([&](const JointModule &joint, size_t index)
                               {
        m_globalData.low_freq.setJointParam(
            static_cast<int>(index),
            joint.jointParams.offset,
            joint.jointParams.ratio,
            joint.jointParams.round_flag
        );
        spdlog::info("更新关节 {} 参数到共享数据区: offset={}, ratio={}, round_flag={}",
                     index, joint.jointParams.offset, joint.jointParams.ratio, joint.jointParams.round_flag); });
}

// ************************ Zhang Fan **************************
bool HumanoidRobot::cstDefaultOutput()
{
    if (!m_globalData.low_freq.m_torqueTestEnabled.load() &&
        !m_globalData.controller_data.zero_force_drag_enable.load())
    {
        for (size_t i = 0; i < NUM_OF_JOINTS; i++)
        {
            jointManager_.setTargetTorque_NM(i, 0);
        }
        return true;
    }
    return false;
}

void HumanoidRobot::updateControllerData()
{
    using namespace controller;
    int write_idx = 1 - current_data_buffer.load();
    data_buffers[write_idx].has_data = true;
    const auto &start_time = m_globalData.high_freq.start_time;
    const auto &current_time = std::chrono::steady_clock::now();
    const long long elapsed_time =
        std::chrono::duration_cast<std::chrono::milliseconds>(current_time - start_time).count();
    data_buffers[write_idx].time_ms = std::move(elapsed_time);

    for (size_t i = 0; i < NUM_OF_JOINTS; ++i)
    {
        data_buffers[write_idx].q.at(i) = jointManager_.getJointPosRad(i);
        data_buffers[write_idx].dq.at(i) = jointManager_.getJointVelRad(i);
        data_buffers[write_idx].tau.at(i) = jointManager_.getJointTau(i);
        data_buffers[write_idx].tau_motor.at(i) = jointManager_.getJointTauMotor(i);
    }

    current_data_buffer.store(write_idx); // 切换缓冲区
}

void HumanoidRobot::runIdentifitionTraj()
{

    for (int i = 0; i < NUM_OF_JOINTS; ++i)
    {
        if (!m_globalData.low_freq.joint_control_status.at(i))
            continue;
        double vel = m_globalData.high_freq.target_vel_rad.at(i);
        // if(vel != 0.0f)
        // {
        //     printf("~joint:%d vel:%.3f\n",i,vel);
        // }

        jointManager_.setTargetVelocity_RAD(i, vel);
    }
}

void HumanoidRobot::runZeroForceDrag()
{
    if (!m_globalData.controller_data.zero_force_drag_enable.load())
    {
        return;
    }
    if (m_globalData.low_freq.m_torqueTestEnabled.load())
    {
        printf("\n\033[31mm_torqueTestEnabled!\033[0m\n");
        return;
    }

    const auto cmds = controller::control_cmd[controller::current_control_cmd.load()].tau_cmd;
    for (size_t i = 0; i < NUM_OF_JOINTS; ++i)
    {
        jointManager_.setTargetTorque_NM(i, cmds.at(i));
    }
}