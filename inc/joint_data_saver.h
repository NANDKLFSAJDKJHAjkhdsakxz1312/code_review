#ifndef JOINT_DATA_SAVER_H
#define JOINT_DATA_SAVER_H
#include <fstream>
#include <thread>
#include <chrono>
#include <iomanip>
#include <sstream>
#include <mutex>
#include <Eigen/Dense>

// 关节数据保存器类
class JointDataSaver {
private:
    std::string filename;
    std::mutex mtx; // 用于线程安全的互斥锁
    bool fileInitialized; // 标记文件是否已初始化

public:
    // 构造函数，指定输出文件名
    JointDataSaver(const std::string& baseFilename = "/home/pi/workspace/ws_ZDL_EC_MoveCapture/extra_files/joint_data_all.txt") {
        // 生成包含时间戳的文件名
        auto now = std::chrono::system_clock::now();
        std::time_t now_time = std::chrono::system_clock::to_time_t(now);
        std::tm local_tm;
#ifdef _WIN32
        localtime_s(&local_tm, &now_time);
#else
        localtime_r(&now_time, &local_tm);
#endif
        
        std::stringstream ss;
        ss << baseFilename.substr(0, baseFilename.find_last_of('.')) 
           << "_" << std::put_time(&local_tm, "%Y%m%d%H%M%S")
           << baseFilename.substr(baseFilename.find_last_of('.'));
        filename = ss.str();
        fileInitialized = false;
    }

    // 异步保存关节参数数据的函数
    void asyncSaveJointData(const Eigen::VectorXd& position, 
                           const Eigen::VectorXd& velocity, 
                           const Eigen::VectorXd& acceleration,
                           int index) {
        // 使用lambda表达式创建线程，捕获当前对象的引用和参数
        std::thread([this, position, velocity, acceleration, index]() {
            // 生成当前时间戳
            auto now = std::chrono::system_clock::now();
            std::time_t now_time = std::chrono::system_clock::to_time_t(now);
            std::tm local_tm;
#ifdef _WIN32
            localtime_s(&local_tm, &now_time);
#else
            localtime_r(&now_time, &local_tm);
#endif
            
            // 加锁确保文件操作的线程安全
            std::lock_guard<std::mutex> lock(mtx);
            
            // 打开文件，追加模式
            std::ofstream outFile(filename, std::ios::app);
            if (outFile.is_open()) {
                // 如果是第一次写入，添加文件头
                if (!fileInitialized) {
                    outFile << "Joint Data Log - Started at: " 
                            << std::put_time(&local_tm, "%Y-%m-%d %H:%M:%S") << "\n";
                    outFile << "========================================\n\n";
                    fileInitialized = true;
                }
                
                // 写入当前批次数据
                outFile << "Data Index: " << index << "\n";
                outFile << "Timestamp: " << std::put_time(&local_tm, "%Y-%m-%d %H:%M:%S") << "\n";
                outFile << "Position: " << position.transpose() << "\n";
                outFile << "Velocity: " << velocity.transpose() << "\n";
                outFile << "Acceleration: " << acceleration.transpose() << "\n";
                outFile << "----------------------------------------\n";
                outFile.close();
            }
        }).detach(); // 分离线程，使其后台运行
    }
    
    // 新增函数：保存运动控制数据
    void asyncSaveMotionData(double t, int splineNum, double curBatchStartTime, double curBatchEndTime, 
                            int totalNumOfSpline, double tInspline, double splineEndTime, bool isFifthOrder, 
                            const Eigen::VectorXd& jointPosition, 
                            const Eigen::VectorXd& jointVelocity, 
                            const Eigen::VectorXd& jointAcceleration,
                            const Eigen::VectorXd& motorPositions,
                            const Eigen::VectorXd& motorVelocities,
                            const Eigen::VectorXd& motorAccelerations) {
        std::thread([this, t, splineNum, curBatchStartTime, curBatchEndTime, 
                     totalNumOfSpline, tInspline, splineEndTime, isFifthOrder, 
                     jointPosition, jointVelocity, jointAcceleration,
                     motorPositions, motorVelocities, motorAccelerations]() {
            // 生成当前时间戳
            auto now = std::chrono::system_clock::now();
            std::time_t now_time = std::chrono::system_clock::to_time_t(now);
            std::tm local_tm;
#ifdef _WIN32
            localtime_s(&local_tm, &now_time);
#else
            localtime_r(&now_time, &local_tm);
#endif
            
            // 加锁确保文件操作的线程安全
            std::lock_guard<std::mutex> lock(mtx);
            
            // 打开文件，追加模式
            std::ofstream outFile(filename, std::ios::app);
            if (outFile.is_open()) {
                // 如果是第一次写入，添加文件头
                if (!fileInitialized) {
                    outFile << "Joint Data Log - Started at: " 
                            << std::put_time(&local_tm, "%Y-%m-%d %H:%M:%S") << "\n";
                    outFile << "========================================\n\n";
                    fileInitialized = true;
                }
                
                // 写入运动控制数据
                outFile << "Motion Data Log - Timestamp: " << std::put_time(&local_tm, "%Y-%m-%d %H:%M:%S") << "\n";
                outFile << "t: " << t << "\n";
                outFile << "splineNum: " << splineNum << "\n";
                outFile << "curBatchStartTime: " << curBatchStartTime << "\n";
                outFile << "curBatchEndTime: " << curBatchEndTime << "\n";
                outFile << "totalNumOfSpline: " << totalNumOfSpline << "\n";
                outFile << "tInSpline: " << tInspline << "\n";
                outFile << "splineEndTime: " << splineEndTime << "\n";
                outFile << "Spline Type: " << (isFifthOrder ? "Quintic" : "Cubic") << "\n";
                outFile << "Joint Position: " << jointPosition.transpose() << "\n";
                outFile << "Joint Velocity: " << jointVelocity.transpose() << "\n";
                outFile << "Joint Acceleration: " << jointAcceleration.transpose() << "\n";
                outFile << "Motor Positions: " << motorPositions.transpose() << "\n";
                outFile << "Motor Velocities: " << motorVelocities.transpose() << "\n";
                outFile << "Motor Accelerations: " << motorAccelerations.transpose() << "\n";
                outFile << "----------------------------------------\n";
                outFile.close();
            }
        }).detach(); // 分离线程，使其后台运行
    }
};
#endif