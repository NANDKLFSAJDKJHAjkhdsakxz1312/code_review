#include "communication/MotionCommunicator.h"

#include <arpa/inet.h>
#include <fcntl.h>
#include <netinet/tcp.h>
#include <spdlog/spdlog.h>
#include <sys/socket.h>
#include <unistd.h>

#include <cstring>



MotionCommunicator::MotionCommunicator(GlobalData &globalDataRef) : m_globalData(globalDataRef)
{
  m_shutdownPipe[0] = -1;
  m_shutdownPipe[1] = -1;
}

MotionCommunicator::~MotionCommunicator()
{
  stop();
}

// ============================================================================
// 核心控制逻辑
// ============================================================================

void MotionCommunicator::startTCP()
{
  if (m_com_running.load())
  {
    spdlog::warn("服务正在运行，请先停止再切换模式");
    return;  // 或者先调用 stop() 强制切换
  }

  // 初始化管道
  if (pipe(m_shutdownPipe) == -1)
  {
    spdlog::error("创建管道失败");
    return;
  }
  fcntl(m_shutdownPipe[0], F_SETFL, O_NONBLOCK);
  fcntl(m_shutdownPipe[1], F_SETFL, O_NONBLOCK);

  m_currentMode = CommMode::TCP;
  m_com_running.store(true);

  // 启动 TCP 专用线程
  m_threadBody = std::thread(&MotionCommunicator::receiveLoopBody_TCP, this);
  m_threadHand = std::thread(&MotionCommunicator::receiveLoopHand_TCP, this);

  spdlog::info(">>> TCP 模式已启动 <<<");
}

void MotionCommunicator::startUDP()
{
  if (m_com_running.load())
  {
    spdlog::warn("服务正在运行，请先停止再切换模式");
    return;
  }

  if (pipe(m_shutdownPipe) == -1)
  {
    spdlog::error("创建管道失败");
    return;
  }
  fcntl(m_shutdownPipe[0], F_SETFL, O_NONBLOCK);
  fcntl(m_shutdownPipe[1], F_SETFL, O_NONBLOCK);

  m_currentMode = CommMode::UDP;
  m_com_running.store(true);

  // 启动 UDP 专用线程
  m_threadBody = std::thread(&MotionCommunicator::receiveLoopBody_UDP, this);
  m_threadHand = std::thread(&MotionCommunicator::receiveLoopHand_UDP, this);

  spdlog::info(">>> UDP 模式已启动 <<<");
}

void MotionCommunicator::stop()
{
  if (!m_com_running.load())
    return;

  spdlog::info("正在停止服务...");
  m_com_running.store(false);

  // 1. 发送退出信号
  if (m_shutdownPipe[1] != -1)
  {
    char dummy = 1;
    write(m_shutdownPipe[1], &dummy, 1);
  }

  // 2. 强制关闭所有类型的 Socket，确保 select 立即返回
  if (m_tcpServerFdBody != -1)
  {
    close(m_tcpServerFdBody);
    m_tcpServerFdBody = -1;
  }
  if (m_tcpClientFdBody != -1)
  {
    close(m_tcpClientFdBody);
    m_tcpClientFdBody = -1;
  }
  if (m_tcpServerFdHand != -1)
  {
    close(m_tcpServerFdHand);
    m_tcpServerFdHand = -1;
  }
  if (m_tcpClientFdHand != -1)
  {
    close(m_tcpClientFdHand);
    m_tcpClientFdHand = -1;
  }

  if (m_udpFdBody != -1)
  {
    close(m_udpFdBody);
    m_udpFdBody = -1;
  }
  if (m_udpFdHand != -1)
  {
    close(m_udpFdHand);
    m_udpFdHand = -1;
  }

  // 3. 等待线程结束
  if (m_threadBody.joinable())
    m_threadBody.join();
  if (m_threadHand.joinable())
    m_threadHand.join();

  // 4. 清理管道
  if (m_shutdownPipe[0] != -1)
  {
    close(m_shutdownPipe[0]);
    m_shutdownPipe[0] = -1;
  }
  if (m_shutdownPipe[1] != -1)
  {
    close(m_shutdownPipe[1]);
    m_shutdownPipe[1] = -1;
  }

  m_currentMode = CommMode::None;
  m_globalData.clearAllMotionData();
  spdlog::info("服务已完全停止");
}

// ============================================================================
// Socket 辅助函数
// ============================================================================
int MotionCommunicator::setupTCPServerSocket(int port)
{
  int fd = socket(AF_INET, SOCK_STREAM, 0);
  if (fd < 0)
    return -1;
  int opt = 1;
  setsockopt(fd, SOL_SOCKET, SO_REUSEADDR, &opt, sizeof(opt));
  setsockopt(fd, IPPROTO_TCP, TCP_NODELAY, &opt, sizeof(opt));  // TCP 模式尽量降低延迟

  struct sockaddr_in addr;
  memset(&addr, 0, sizeof(addr));
  addr.sin_family      = AF_INET;
  addr.sin_addr.s_addr = INADDR_ANY;
  addr.sin_port        = htons(port);

  if (bind(fd, (const struct sockaddr *)&addr, sizeof(addr)) < 0)
  {
    close(fd);
    return -1;
  }
  if (listen(fd, 1) < 0)
  {
    close(fd);
    return -1;
  }
  return fd;
}

int MotionCommunicator::setupUDPSocket(int port)
{
  int fd = socket(AF_INET, SOCK_DGRAM, 0);
  if (fd < 0)
    return -1;
  int opt = 1;
  setsockopt(fd, SOL_SOCKET, SO_REUSEADDR, &opt, sizeof(opt));
  int rcvbuf = 1024 * 1024;
  setsockopt(fd, SOL_SOCKET, SO_RCVBUF, &rcvbuf, sizeof(rcvbuf));

  struct sockaddr_in addr;
  memset(&addr, 0, sizeof(addr));
  addr.sin_family      = AF_INET;
  addr.sin_addr.s_addr = INADDR_ANY;
  addr.sin_port        = htons(port);

  if (bind(fd, (const struct sockaddr *)&addr, sizeof(addr)) < 0)
  {
    close(fd);
    return -1;
  }
  return fd;
}

int MotionCommunicator::recvExact(int fd, char *buf, int len)
{
  int received = 0;
  while (received < len)
  {
    int ret = recv(fd, buf + received, len - received, 0);
    if (ret <= 0)
      return ret;
    received += ret;
  }
  return received;
}

// ============================================================================
// TCP 线程实现 (Body)
// ============================================================================
void MotionCommunicator::receiveLoopBody_TCP()
{
  m_tcpServerFdBody = setupTCPServerSocket(PORT_BODY);
  if (m_tcpServerFdBody < 0)
  {
    spdlog::error("[TCP] Body Server 启动失败");
    return;
  }

  struct sockaddr_in clientAddr;
  socklen_t addrLen = sizeof(clientAddr);
  MotionNetPacket_body packet;

  while (m_com_running.load())
  {
    // 1. Accept 阶段
    fd_set readfds;
    FD_ZERO(&readfds);
    FD_SET(m_tcpServerFdBody, &readfds);
    FD_SET(m_shutdownPipe[0], &readfds);
    int max_fd = std::max(m_tcpServerFdBody, m_shutdownPipe[0]);

    if (select(max_fd + 1, &readfds, NULL, NULL, NULL) < 0)
      break;
    if (FD_ISSET(m_shutdownPipe[0], &readfds))
      break;

    if (FD_ISSET(m_tcpServerFdBody, &readfds))
    {
      int clientFd = accept(m_tcpServerFdBody, (struct sockaddr *)&clientAddr, &addrLen);
      if (clientFd < 0)
        continue;

      m_tcpClientFdBody = clientFd;
      spdlog::info("[TCP] Body 客户端已连接");

      int opt = 1;
      setsockopt(clientFd, IPPROTO_TCP, TCP_NODELAY, &opt, sizeof(opt));

      // 2. 数据接收阶段
      while (m_com_running.load())
      {
        FD_ZERO(&readfds);
        FD_SET(clientFd, &readfds);
        FD_SET(m_shutdownPipe[0], &readfds);
        max_fd = std::max(clientFd, m_shutdownPipe[0]);

        if (select(max_fd + 1, &readfds, NULL, NULL, NULL) < 0)
          break;
        if (FD_ISSET(m_shutdownPipe[0], &readfds))
        {
          close(clientFd);
          m_tcpClientFdBody = -1;
          return;
        }

        if (FD_ISSET(clientFd, &readfds))
        {
          int ret = recvExact(clientFd, (char *)&packet, sizeof(packet));
          if (ret <= 0)
          {
            spdlog::warn("[TCP] Body 客户端断开");
            close(clientFd);
            m_tcpClientFdBody = -1;
            break;  // 回到 Accept
          }
          if (packet.header.magic == PACKET_MAGIC)
          {
            m_globalData.pushBodyData(packet);
          }
        }
      }
    }
  }
}

// ============================================================================
// UDP 线程实现 (Body)
// ============================================================================
void MotionCommunicator::receiveLoopBody_UDP()
{
  m_udpFdBody = setupUDPSocket(PORT_BODY);
  if (m_udpFdBody < 0)
  {
    spdlog::error("[UDP] Body Server 启动失败");
    return;
  }

  struct sockaddr_in clientAddr;
  socklen_t addrLen = sizeof(clientAddr);
  MotionNetPacket_body packet;

  while (m_com_running.load())
  {
    fd_set readfds;
    FD_ZERO(&readfds);
    FD_SET(m_udpFdBody, &readfds);
    FD_SET(m_shutdownPipe[0], &readfds);
    int max_fd = std::max(m_udpFdBody, m_shutdownPipe[0]);

    if (select(max_fd + 1, &readfds, NULL, NULL, NULL) < 0)
      break;
    if (FD_ISSET(m_shutdownPipe[0], &readfds))
      break;

    if (FD_ISSET(m_udpFdBody, &readfds))
    {
      int ret = recvfrom(m_udpFdBody, (char *)&packet, sizeof(packet), 0, (struct sockaddr *)&clientAddr, &addrLen);
      if (ret == sizeof(packet))
      {
        if (packet.header.magic == PACKET_MAGIC)
        {
          m_globalData.pushBodyData(packet);
        }
      }
    }
  }
}

// ============================================================================
// HAND 线程实现 (TCP 版)
// ============================================================================
void MotionCommunicator::receiveLoopHand_TCP()
{
  // 1. 启动 TCP Server
  m_tcpServerFdHand = setupTCPServerSocket(PORT_HAND);
  if (m_tcpServerFdHand < 0)
  {
    spdlog::error("[TCP] Hand Server 启动失败 (Port: {})", PORT_HAND);
    return;
  }
  spdlog::info("[TCP] Hand Server 监听中...");

  struct sockaddr_in clientAddr;
  socklen_t addrLen = sizeof(clientAddr);
  MotionNetPacket_hand packet;  // 注意：使用 Hand 数据包结构

  while (m_com_running.load())
  {
    // ---------------------------------------------------------
    // 第一阶段：Accept 等待连接
    // ---------------------------------------------------------
    fd_set readfds;
    FD_ZERO(&readfds);
    FD_SET(m_tcpServerFdHand, &readfds);
    FD_SET(m_shutdownPipe[0], &readfds);  // 监听退出管道

    int max_fd = std::max(m_tcpServerFdHand, m_shutdownPipe[0]);

    // 阻塞等待连接或退出信号
    int activity = select(max_fd + 1, &readfds, NULL, NULL, NULL);

    if (activity < 0 && errno != EINTR)
      break;  // Select 错误
    if (FD_ISSET(m_shutdownPipe[0], &readfds))
      break;  // 收到退出信号

    // 如果有新连接请求
    if (FD_ISSET(m_tcpServerFdHand, &readfds))
    {
      int clientFd = accept(m_tcpServerFdHand, (struct sockaddr *)&clientAddr, &addrLen);
      if (clientFd < 0)
        continue;

      m_tcpClientFdHand = clientFd;
      spdlog::info("[TCP] Hand 客户端已连接");

      // 设置 NoDelay，降低手部动作延迟
      int opt = 1;
      setsockopt(clientFd, IPPROTO_TCP, TCP_NODELAY, &opt, sizeof(opt));

      // ---------------------------------------------------------
      // 第二阶段：Recv 数据接收循环
      // ---------------------------------------------------------
      while (m_com_running.load())
      {
        FD_ZERO(&readfds);
        FD_SET(clientFd, &readfds);
        FD_SET(m_shutdownPipe[0], &readfds);
        max_fd = std::max(clientFd, m_shutdownPipe[0]);

        activity = select(max_fd + 1, &readfds, NULL, NULL, NULL);

        if (activity < 0 && errno != EINTR)
        {
          close(clientFd);
          m_tcpClientFdHand = -1;
          break;
        }

        // 检查退出信号
        if (FD_ISSET(m_shutdownPipe[0], &readfds))
        {
          close(clientFd);
          m_tcpClientFdHand = -1;
          return;  // 直接退出线程
        }

        // 接收数据
        if (FD_ISSET(clientFd, &readfds))
        {
          // 使用 recvExact 确保收到完整的包
          int ret = recvExact(clientFd, (char *)&packet, sizeof(packet));

          if (ret <= 0)
          {
            spdlog::warn("[TCP] Hand 客户端断开连接");
            close(clientFd);
            m_tcpClientFdHand = -1;
            break;  // 跳出内层循环，回到 Accept 等待重连
          }

          // 校验并分发
          if (packet.header.magic == PACKET_MAGIC)
          {
            m_globalData.pushHandData(packet);
          }
          else
          {
            spdlog::warn("[TCP] Hand 数据包校验失败 (Magic: {:x})", packet.header.magic);
            // TCP 流如果错位很难恢复，通常选择断开重连，或者寻找下一个头（此处简化处理）
          }
        }
      }
    }
  }
  // 线程结束前确保关闭 socket（虽然 stop() 里也关了，双重保险）
  if (m_tcpServerFdHand != -1)
  {
    close(m_tcpServerFdHand);
    m_tcpServerFdHand = -1;
  }
}

// ============================================================================
// HAND 线程实现 (UDP 版)
// ============================================================================
void MotionCommunicator::receiveLoopHand_UDP()
{
  // 1. 启动 UDP Socket
  m_udpFdHand = setupUDPSocket(PORT_HAND);
  if (m_udpFdHand < 0)
  {
    spdlog::error("[UDP] Hand Server 启动失败 (Port: {})", PORT_HAND);
    return;
  }
  spdlog::info("[UDP] Hand Server 监听中...");

  struct sockaddr_in clientAddr;
  socklen_t addrLen = sizeof(clientAddr);
  MotionNetPacket_hand packet;  // 使用 Hand 包结构

  while (m_com_running.load())
  {
    fd_set readfds;
    FD_ZERO(&readfds);
    FD_SET(m_udpFdHand, &readfds);
    FD_SET(m_shutdownPipe[0], &readfds);

    int max_fd = std::max(m_udpFdHand, m_shutdownPipe[0]);

    // 等待数据
    int activity = select(max_fd + 1, &readfds, NULL, NULL, NULL);

    if (activity < 0 && errno != EINTR)
      break;
    if (FD_ISSET(m_shutdownPipe[0], &readfds))
      break;

    // 接收 UDP 数据
    if (FD_ISSET(m_udpFdHand, &readfds))
    {
      // UDP 是基于报文的，一次 recvfrom 就是一个完整的包
      int ret = recvfrom(m_udpFdHand, (char *)&packet, sizeof(packet), 0, (struct sockaddr *)&clientAddr, &addrLen);

      if (ret > 0)
      {
        // 简单的包大小校验
        if (ret != sizeof(packet))
        {
          // spdlog::warn("[UDP] Hand 包大小不匹配: {} != {}", ret, sizeof(packet));
          continue;
        }

        // 协议头校验
        if (packet.header.magic == PACKET_MAGIC)
        {
          m_globalData.pushHandData(packet);
        }
        else
        {
          // UDP 经常会收到杂包，warn 可能会刷屏，建议 debug
          // spdlog::debug("[UDP] Hand 魔数错误");
        }
      }
    }
  }

  if (m_udpFdHand != -1)
  {
    close(m_udpFdHand);
    m_udpFdHand = -1;
  }
}