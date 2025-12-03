#ifndef ECMASTER_H
#define ECMASTER_H

#include "config.h"
#include <ecrt.h>
#include <cstdint>
#include <vector>
#include <memory>
#include <stdexcept>
#include <functional>
#include <thread>
#include <mutex>
#include <condition_variable>
#include <atomic>
#include "GlobalData.h"

/**
 * @brief EtherCAT主站类
 * 基于IGH库的简洁封装，支持配置驱动的从站和PDO管理
 */
class ecmaster
{
public:
    /**
     * @brief 构造函数
     * @param config 主站配置
     */
    explicit ecmaster(std::unique_ptr<MasterConfig> config);

    /**
     * @brief 析构函数
     */
    ~ecmaster();

    // 禁止拷贝和赋值
    ecmaster(const ecmaster &) = delete;
    ecmaster &operator=(const ecmaster &) = delete;

    /**
     * @brief 初始化主站和从站配置
     * @return 成功返回true，失败返回false
     */
    bool initialize();

    bool start_old();

    /**
     * @brief 启动主站（激活和注册PDO）
     * @return 成功返回true，失败返回false
     */
    bool start();

    /**
     * @brief 停止主站
     */
    void stop();

    /**
     * @brief 获取过程数据大小
     * @return 过程数据大小（字节）
     */
    size_t getProcessDataSize() const { return process_data_size_; }

    /**
     * @brief 检查主站是否运行中
     * @return 运行中返回true
     */
    bool isRunning() const { return cycle_running_; }

    /**
     * @brief 获取周期计数器
     * @return 已执行的周期数
     */
    uint64_t getCycleCount() const { return cycle_count_; }

    // 定义周期回调函数类型
    using CycleCallback = std::function<void(uint8_t *, size_t, uint64_t)>;

    // 定义配置回调函数类型
    using ConfigCallback = std::function<void()>;

    /**
     * @brief 设置配置回调函数
     * @param callback 配置回调函数
     */
    void set_config_callback(ConfigCallback callback);
    void set_receive_callback(ConfigCallback callback);
    void set_cycle_callback(ConfigCallback callback);
    void set_test_callback(ConfigCallback callback);

    void setRealtimeThreadAttributes();

    void updatePdoEntryAddresses();

    // 定义PDO条目信息结构
    struct PdoEntryInfo
    {
        uint16_t index;
        uint8_t subindex;
        uint8_t bit_length = 0; // 可选：位长度
    };

    // 在类定义中添加非模板版本的声明
    bool try_register_pdo_entry(uint32_t &offset,
                                uint16_t slave_position,
                                const PdoEntryInfo &entry_info,
                                uint16_t slave_alias = 0);

    template <typename T>
    bool try_register_pdo_entry(T *&addr, uint16_t slave_position,
                                const PdoEntryInfo &entry_info,
                                uint16_t slave_alias = 0)
    {
        // 为每个PDO条目创建独立的偏移量存储
        auto offset_ptr = std::make_shared<uint32_t>(0);
        if (try_register_pdo_entry(*offset_ptr, slave_position, entry_info, slave_alias))
        {
            // 保存offset的智能指针和setter函数
            pdo_address_mappings_.push_back(std::make_pair(
                [&addr](void *new_addr)
                {
                    addr = static_cast<T *>(new_addr);
                },
                offset_ptr));
            return true;
        }
        return false;
    }

private:
    std::unique_ptr<MasterConfig> config_;

    // EtherCAT定义的过程结构
    ec_master_t *master;
    ec_master_state_t master_state;
    ec_domain_t *domain1;
    ec_domain_state_t domain1_state;
    uint8_t *domain1_pd;
    size_t process_data_size_;

    // 状态标志
    bool initialized_;
    bool cycle_running_;
    bool dc_synced_;
    uint64_t cycle_count_;

    // 状态结构体
    ec_master_state_t master_state_;
    ec_domain_state_t domain_state_;
    std::vector<ec_slave_config_state_t> slave_states_;

    // 从站配置列表
    std::vector<ec_slave_config_t *> slave_configs_;

    ConfigCallback config_callback_;
    ConfigCallback receive_callback_;
    ConfigCallback cycle_callback_;
    ConfigCallback test_callback_;

    // PDO注册信息列表（用于配置阶段）
    std::vector<ec_pdo_entry_reg_t> pdo_registrations_;

    // 线程控制相关
    pthread_t cycle_thread_;
    // std::atomic<bool> thread_running_;
    std::mutex thread_mutex_;
    std::condition_variable thread_cv_;

    // 私有周期执行函数
    void runCycle();

    std::vector<ec_pdo_entry_reg_t> pdo_entries;

    // 状态检查函数
    void checkMasterState();
    void checkDomainState();
    void checkSlaveStates();

    // void show_offset_addr();
    ec_slave_config_t *configureSlave(const SlaveConfig &slave_config);

    // 存储PDO地址更新函数和偏移量的配对信息
    std::vector<std::pair<std::function<void(void *)>, std::shared_ptr<uint32_t>>> pdo_address_mappings_;

    // 控制线程生命周期的标志
    std::atomic<bool> thread_running_{false};

    // 控制是否发送 EtherCAT 帧 (用于维持 DC)
    std::atomic<bool> send_frames_{false};

    // 控制是否执行用户逻辑 (地址映射完成后开启)
    std::atomic<bool> logic_enabled_{false};
    // GlobalData& m_global_data; //全局数据区指针，仅用于测试
};

#endif // ECMASTER_H