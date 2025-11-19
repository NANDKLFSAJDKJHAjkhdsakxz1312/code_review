#ifndef HUMANOIDROBOT_H
#define HUMANOIDROBOT_H

#include <cstdint>
#include <atomic>
#include <array>
#include <qiuniu/init.h>
#include <signal.h>
#include <mutex>
#include "ecat/task.hpp"
#include "joint_data_saver.h"
#include "joints_manager.h"
#include "GlobalData.h"

class HumanoidRobot
{
public:
    HumanoidRobot();
    ~HumanoidRobot();
    bool init_jointmanager(const std::string &configPath);

private:
    void executeReturnToZero();
    bool isReturnToZeroCompleted();
    void updateJointParamsToGlobal();
public:


    void requestReturnToZero();                                                                                // 请求回零操作
    bool isReturnToZeroInProgress() const { return m_globalData.low_freq.m_returnToZeroInProgress.load(); }    // 获取回零状态

private:
    ecat::task *mainTask;
    JointManager jointManager_;
    GlobalData& m_globalData; // 指向全局数据的指针
    void lockMemoryForRealtime();  // 锁定内存，保证任务在运行时，不会被其他进程打断
    
    // 每个周期的顺序:receive->cycle->send【手册-快速入门指南-p5】
    void taskInfo_Set(const TaskInitParams &args); // 任务信息设置,包括优先级，亲合度，循环时间等等
    void taskConfigCallback_set();                 // 任务配置回调函数设置,任务启动后只【运行一次】，主要用于注册PDO                                
    void taskReceiveCallback_set();                // 设置receive回调函数，在接收到数据[后]的回调函数，用于分析状态字是否出现错误【Ethercat-task.hpp源码】
    void taskCycleCallback_set();                  // 设置任务循环执行函数，用于更新位置、速度等信息，同时其中创建了一个计算线程
    void taskSendCallback_set();                   // 设置send回调函数，在本周期发送数据[后]的回调函数，用来设置下一周期的控制字

    void updateAllJointDataToGlobal();
    void handleSliderControlUpdates();
    void handleTrajectoryDataUpdates();
    void handleSinusoidalData();
    void handlePositionCheck();
    void handleTorque();
    void handleVelocityDataUpdates();
    void handleReturnToZero();
    void updateReturnToZeroProgress();

public:
    void taskStart();                              // 启动任务，启动主站
    void taskStop();                               // 停止任务，关闭任务

    void resetEnableCounter();
    void requestDisable();
    void handleEnableSequence();
    
    void taskInit(const TaskInitParams &args); // 将以上几个set函数一次性设置并启动任务,可以由窗口调用

    // static void stop(int sig, HumanoidRobot* robot = nullptr);

private:
    std::atomic<uint8_t> enable_sequence_index{0};
    std::atomic<uint8_t> enable_cycle_counter{0};  // 上使能周期计数器
    std::atomic<uint8_t> disable_cycle_counter{0};  // 下使能周期计数器
    std::atomic<uint8_t> disable_attempts{0};       // 下使能发送次数
    
    void handleEnableProgress();
    void handleDisableProgress();
    void handleEnableError();

// private:
//     // 添加以下成员变量
//     std::ofstream currentDataFile;
//     std::chrono::steady_clock::time_point startTime;
//     int cycleCount;
//     bool isRecording;
//     std::string currentDataFilename;
    
//     // 辅助函数：生成带时间戳的文件名
//     std::string generateTimestampFilename(const std::string &baseName, const std::string &extension)
//     {
//         auto now = std::chrono::system_clock::now();
//         auto in_time_t = std::chrono::system_clock::to_time_t(now);

//         std::stringstream ss;
//         ss << std::put_time(std::localtime(&in_time_t), "%Y%m%d_%H%M%S");
//         return baseName + "_" + ss.str() + "." + extension;
//     }

// *********** Zhang Fan *************
private:
    bool cstDefaultOutput();
    void runIdentifitionTraj();
    void runZeroForceDrag();
    void updateControllerData();
};


#endif // HUMANOIDROBOT_H

