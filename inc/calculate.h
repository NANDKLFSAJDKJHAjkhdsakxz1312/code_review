#ifndef CALCULATE_H
#define CALCULATE_H

#include "spdlog/spdlog.h"
#include "excute_motion_capture_data.h"
#include "basic_struct.h"
#include "GlobalData.h"
#include <pthread.h>
#include <atomic>
#include <string>
#include <vector>

class CalculateClass {
public:
    CalculateClass();
    ~CalculateClass();
    
    // 启动/停止计算任务
    bool creatThreads(const std::string& file_path);
    void startComputation();
    void stopComputation();
    bool isComputing() const { return computationActive.load(); }
    
    // 文件操作
    void changeDataFileAndSet(const std::string& new_file_path);
    const std::string& currentDataFile() const { return currentFilePath; }
    
    // 配置方法
    void setSpeedFactor(double factor) { 
        speedFactor = factor; 
        spdlog::info("速度因子更新为: {}", speedFactor);
    }
    void setJointParams(const JointParam *params) {
        for (int i = 0; i < NUM_OF_JOINTS; ++i) {
            jointParams[i] = params[i];
        }
    }

private:
    // 线程函数
    static void* transThreadFunc(void* arg);
    static void* coeffsThreadFunc(void* arg);
    
    // 添加线程取消支持
    std::atomic<bool> m_cancelRequested{false};

    void transLoop();
    void coeffsLoop();
    void computeTrajectory();
    
    // 工具函数
    void resetComputationState();
    void updateSegmentCoefficients(const BatchSplineCoefficients &batchCoeffs);
    void safeStopThreads();
    void initializeNewComputation();
    void convertToMotorPositions();
 
    GlobalData& m_globalData; // 指向全局数据的指针
    
private:
    // 线程状态
    pthread_t transThread;
    pthread_t coeffsThread;
    std::atomic<bool> computationActive;
    std::atomic<bool> transThreadRunning;
    std::atomic<bool> coeffsThreadRunning;
    
    // 文件管理
    std::string currentFilePath;
    std::atomic<bool> fileChanged;
    pthread_mutex_t fileMutex;
    
    // 计算状态
    std::atomic<double> t_global;
    std::atomic<int> splineNum;
    std::atomic<double> speedFactor;
    // std::atomic<bool> startProcessing;
    bool hasInitialCoeffs;
    bool hasCurrentCoeffs;
    int curBatchIndex;
    int curBatchSize;
    double curBatchStartTime;
    double curBatchEndTime;
    
    double jointPosition[JOINTS_NUM];
    double jointVelocity[JOINTS_NUM];
    double jointAcceleration[JOINTS_NUM];
    int32_t motorPositions[NUM_OF_JOINTS];
    int32_t motorVelocities[NUM_OF_JOINTS];
    int32_t motorAccelerations[NUM_OF_JOINTS];
    JointParam jointParams[JOINTS_NUM];
    
    // 计算资源
    excute_motion_capture_data *trajectoryData;
    BatchSplineCoefficients *batchCoeffs;
    std::vector<Eigen::VectorXd> currentCubicCoeffs;
    std::vector<Eigen::VectorXd> currentQuinticCoeffs;
    
    // 同步原语
    pthread_mutex_t startMutex;
    pthread_cond_t startCond;

    int calMotorPos(const double &jointAng, bool &roundFlag, int &offset);
    int calMotorVel(const double &jointVel, bool &roundFlag, int &ratio);
    int calMotorAcl(const double &jointAcl, bool &roundFlag, int &ratio);

private:
    static constexpr double ANGLE_OFFSET = 180.0;
    static constexpr double FULL_CIRCLE_DEG = 360.0;
    static constexpr int HALF_ROTATION_OFFSET = 131072;
    static constexpr int FULL_ROTATION_PULSES = 262144;

};

#endif // MOTION_COMPUTE_H