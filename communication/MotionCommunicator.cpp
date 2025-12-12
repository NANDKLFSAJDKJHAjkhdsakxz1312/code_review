#include "MotionCommunicator.h"
#include <sys/socket.h>
#include <unistd.h>
#include <cstring>
#include <spdlog/spdlog.h> // 假设你使用spdlog

MotionCommunicator::MotionCommunicator(GlobalData& globalDataRef)
    : m_globalData(globalDataRef)
{
}

MotionCommunicator::~MotionCommunicator()
{
    stop();
}

void MotionCommunicator::start()
{
    if (m_running.load()) return;
    
    m_running.store(true);
    m_recvThread = std::thread(&MotionCommunicator::receiveLoop, this);
    spdlog::info("通信线程已启动");
}

void MotionCommunicator::stop()
{
    if (!m_running.load()) return;

    m_running.store(false);
    
    // 强制关闭 Socket 以解除阻塞
    if (m_clientFd != -1) close(m_clientFd);
    if (m_serverFd != -1) close(m_serverFd);

    if (m_recvThread.joinable()) {
        m_recvThread.join();
    }
    spdlog::info("通信线程已停止");
}

void MotionCommunicator::initServer()
{
    m_serverFd = socket(AF_INET, SOCK_STREAM, 0);
    if (m_serverFd < 0) {
        spdlog::error("Socket创建失败");
        return;
    }

    int opt = 1;
    setsockopt(m_serverFd, SOL_SOCKET, SO_REUSEADDR, &opt, sizeof(opt));

    memset(&m_serverAddr, 0, sizeof(m_serverAddr));
    m_serverAddr.sin_family = AF_INET;
    m_serverAddr.sin_addr.s_addr = INADDR_ANY;
    m_serverAddr.sin_port = htons(TCP_PORT);

    if (bind(m_serverFd, (const struct sockaddr*)&m_serverAddr, sizeof(m_serverAddr)) < 0) {
        spdlog::error("Bind失败");
        close(m_serverFd); m_serverFd = -1;
        return;
    }

    if (listen(m_serverFd, 1) < 0) {
        spdlog::error("Listen失败");
        close(m_serverFd); m_serverFd = -1;
        return;
    }
}

int MotionCommunicator::recvExact(int fd, char* buf, int len)
{
    int received = 0;
    while (received < len) {
        int ret = recv(fd, buf + received, len - received, 0);
        if (ret <= 0) return ret; // 错误或连接关闭
        received += ret;
    }
    return received;
}

void MotionCommunicator::receiveLoop()
{
    initServer();
    if (m_serverFd < 0) return;

    struct sockaddr_in clientAddr;
    socklen_t addrLen = sizeof(clientAddr);

    while (m_running.load())
    {
        spdlog::info("等待客户端连接...");
        
        // accept 会阻塞，直到有连接或Socket被关闭
        int clientFd = accept(m_serverFd, (struct sockaddr*)&clientAddr, &addrLen);
        if (clientFd < 0) {
            if (m_running.load()) spdlog::error("Accept失败, 重试...");
            continue;
        }

        m_clientFd = clientFd;
        spdlog::info("客户端已连接");

        MotionNetPacket packet;
        
        // 连接建立后的读取循环
        while (m_running.load())
        {
            // 1. 读取完整的数据包
            // sizeof(MotionNetPacket) 包含了 Header, Body, Hands
            int ret = recvExact(clientFd, (char*)&packet, sizeof(packet));

            if (ret <= 0) {
                spdlog::warn("客户端断开连接");
                close(clientFd);
                m_clientFd = -1;
                break; // 跳出内层循环，重新回到 accept
            }

            // 2. 简单的校验
            if (packet.header.magic != PACKET_MAGIC) {
                spdlog::warn("数据包魔数错误，丢弃或断开");
                // 严格模式下应断开，宽松模式下可尝试寻找包头
                close(clientFd);
                break;
            }

            // 3. 更新到全局数据区
            // 这里仅仅是搬运，不进行复杂的数学计算
            m_globalData.pushRawData(packet);
        }
    }
}