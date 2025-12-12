#pragma once
#include <thread>
#include <atomic>
#include <netinet/in.h>
#include "GlobalData.h"
#include "communication/MotionProtocol.h"

class MotionCommunicator {
public:
    // 构造函数传入全局数据引用
    MotionCommunicator(GlobalData& globalDataRef);
    ~MotionCommunicator();

    void start(); // 启动接收线程
    void stop();  // 停止接收
    void receiveLoop(); // 线程主循环
    void initServer();  // 初始化Socket
    int recvExact(int fd, char* buf, int len); // 辅助读取函数

private:
    GlobalData& m_globalData; // 引用全局数据
    
    std::atomic<bool> m_running{false};
    std::thread m_recvThread;

    int m_serverFd = -1;
    int m_clientFd = -1;
    struct sockaddr_in m_serverAddr;
};