#include "ecmaster.h"
#include <iostream>
#include <vector>
#include <sys/mman.h> /* mlockall() */
#include <sched.h>    /* sched_setscheduler() */
#include <time.h>     /* clock_gettime() */
#include <string.h>
#include <sys/resource.h>
#include <sys/time.h>
#include <sys/types.h>
#include <unistd.h>
#include <signal.h>
#include "spdlog/spdlog.h"

#define SYNC_CYCLE_COUNT (2)
#define MAX_SAFE_STACK (8 * 1024)
#define NSEC_PER_SEC (1000000000)
#define TIMESPEC2NS(T) ((uint64_t)(T).tv_sec * NSEC_PER_SEC + (T).tv_nsec)
#define sign(val) \
    ({ typeof (val) _val = (val); \
    ((_val > 0) - (_val < 0)); })
static unsigned int sync_ref_counter = 0;
static unsigned int cycle_ns = 8000000; /* 8 ms */

/****************************************************************************/

/****************************************************************************/

void stack_prefault(void)
{
    unsigned char dummy[MAX_SAFE_STACK];

    memset(dummy, 0, MAX_SAFE_STACK);
}

struct timespec timespec_add(struct timespec time1, struct timespec time2)
{
    struct timespec result;

    if ((time1.tv_nsec + time2.tv_nsec) >= NSEC_PER_SEC)
    {
        result.tv_sec = time1.tv_sec + time2.tv_sec + 1;
        result.tv_nsec = time1.tv_nsec + time2.tv_nsec - NSEC_PER_SEC;
    }
    else
    {
        result.tv_sec = time1.tv_sec + time2.tv_sec;
        result.tv_nsec = time1.tv_nsec + time2.tv_nsec;
    }

    return result;
}
/****************************************************************************/
ecmaster::ecmaster(std::unique_ptr<MasterConfig> config)
    : config_(std::move(config)), master(NULL), master_state({}), domain1(NULL), domain1_state({}), domain1_pd(NULL), process_data_size_(8192), initialized_(false), cycle_running_(false), cycle_count_(0)
{
    thread_running_.store(false);
}

ecmaster::~ecmaster()
{
    stop();

    if (master)
    {
        ecrt_release_master(master);
    }

    spdlog::info("EtherCAT master destroyed");
}

// 修改initialize函数，移除可能引起混淆的部分
bool ecmaster::initialize()
{
    if (initialized_)
    {
        spdlog::info("Master already initialized");
        return true;
    }

    if (mlockall(MCL_CURRENT | MCL_FUTURE) == -1)
    {
        perror("mlockall failed");
        return -1;
    }
    try
    {
        // 请求主站
        master = ecrt_request_master(config_->master_id);
        if (!master)
        {
            throw std::runtime_error("Failed to request EtherCAT master");
        }

        // 创建域
        domain1 = ecrt_master_create_domain(master);
        if (!domain1)
        {
            throw std::runtime_error("Failed to create domain");
        }

        // 配置从站（只配置，不注册PDO）
        for (const auto &slave_config : config_->slaves)
        {
            // 输出当前slave的信息
            spdlog::info("Configuring slave at position {}: {}:{}:{}",
                         slave_config.position, slave_config.alias,
                         slave_config.vendor_id, slave_config.product_code);

            ec_slave_config_t *sc = configureSlave(slave_config);
            if (!sc)
            {
                throw std::runtime_error("Failed to configure slave at position " +
                                         std::to_string(slave_config.position));
            }
            slave_configs_.push_back(sc);
        }

        initialized_ = true;
        spdlog::info("EtherCAT master initialized with {} slave(s)", config_->slaves.size());
        return true;
    }
    catch (const std::exception &e)
    {
        spdlog::error("Initialization error: {}", e.what());
        return false;
    }
}
bool ecmaster::start()
{
    if (!initialized_)
    {
        spdlog::warn("未初始化");
        return false;
    }

    // 1. 先创建线程，让它空跑起来
    thread_running_ = true;
    send_frames_ = false;   // 此时不发包
    logic_enabled_ = false; // 此时不跑逻辑

    // 创建具有实时属性的线程
    pthread_attr_t attr;
    struct sched_param param;
    pthread_attr_init(&attr);

    // 设置调度策略和优先级
    param.sched_priority = 98;
    pthread_attr_setschedpolicy(&attr, SCHED_FIFO);
    pthread_attr_setschedparam(&attr, &param);
    pthread_attr_setinheritsched(&attr, PTHREAD_EXPLICIT_SCHED);

    int ret = pthread_create(&cycle_thread_, &attr, [](void *arg) -> void *
                             {
        static_cast<ecmaster*>(arg)->runCycle();
        return nullptr; }, this);

    // 等待一小会儿让线程跑起来并进入 nanosleep 状态
    usleep(10000);

    try
    {
        // 调用配置回调函数（如果已设置）
        if (config_callback_)
        {
            spdlog::info("Calling config callback function");
            config_callback_();
        }

        // 将pdo_entries中的所有内容存储到一个固定大小的数组中并注册
        if (!pdo_entries.empty())
        {
            // 创建一个以空条目结尾的数组

            ec_pdo_entry_reg_t terminator = {};
            pdo_entries.push_back(terminator);

            // 注册PDO条目
            ecrt_domain_reg_pdo_entry_list(domain1, pdo_entries.data());
            spdlog::info("size of reg pdo_entries: {}", pdo_entries.size());
        }

        spdlog::info("Activating Master...");

        // 2. 激活主站 (Kernel 开始计时)
        if (ecrt_master_activate(master) < 0)
        {
            throw std::runtime_error("Failed to activate master");
        }

        // 3. 获取域指针 (此时 RT 线程正在发全 0 数据，这是安全的)
        if (!(domain1_pd = ecrt_domain_data(domain1)))
        {
            throw std::runtime_error("Failed to get domain data");
        }
        // 4.立即通知 RT 线程开始发送空帧
        // 这一步几乎没有延迟，保证了从站立刻收到数据，防止 DC 超时
        send_frames_ = true;

        spdlog::info("Master activated, Sync frames started. Mapping addresses...");

        // 5. 执行耗时的地址绑定 (此时依然在发全 0 数据)
        // 这里的耗时不再会影响 DC 同步了！
        process_data_size_ = ecrt_domain_size(domain1);
        updatePdoEntryAddresses();

        spdlog::info("Address mapping done. Enabling logic.");

        // 6. 最后开启用户逻辑
        // 此时 domain1_pd 和 程序变量的映射已建立，可以安全读写了
        logic_enabled_ = true;

        return true;
    }
    catch (const std::exception &e)
    {
        thread_running_ = false; // 停止线程
        pthread_join(cycle_thread_, nullptr);
        spdlog::error("Start failed: {}", e.what());
        return false;
    }
}

bool ecmaster::start_old()
{
    if (!initialized_)
    {
        spdlog::error("Master not initialized");
        return false;
    }

    {
        // std::lock_guard<std::mutex> lock(thread_mutex_);
        if (thread_running_.load() != 0)
        {
            spdlog::info("Master already running");
            return true;
        }
    }

    try
    {
        // 调用配置回调函数（如果已设置）
        if (config_callback_)
        {
            spdlog::info("Calling config callback function");
            config_callback_();
        }

        // 将pdo_entries中的所有内容存储到一个固定大小的数组中并注册
        if (!pdo_entries.empty())
        {
            // 创建一个以空条目结尾的数组

            ec_pdo_entry_reg_t terminator = {};
            pdo_entries.push_back(terminator);

            // 注册PDO条目
            ecrt_domain_reg_pdo_entry_list(domain1, pdo_entries.data());
            spdlog::info("size of reg pdo_entries: {}", pdo_entries.size());
        }
        // 激活主站
        if (ecrt_master_activate(master) < 0)
        {
            throw std::runtime_error("Failed to activate master");
        }

        if (!(domain1_pd = ecrt_domain_data(domain1)))
        {
            return -1;
        }

        // 更新PDO映射地址
        process_data_size_ = ecrt_domain_size(domain1);
        // 更新PDO条目地址
        updatePdoEntryAddresses();

        // 启动周期任务线程
        {
            // std::lock_guard<std::mutex> lock(thread_mutex_);
            thread_running_.store(1);
        }

        // 创建具有实时属性的线程
        pthread_attr_t attr;
        struct sched_param param;

        // 初始化线程属性
        pthread_attr_init(&attr);

        // 设置调度策略和优先级
        param.sched_priority = 98;
        pthread_attr_setschedpolicy(&attr, SCHED_FIFO);
        pthread_attr_setschedparam(&attr, &param);
        pthread_attr_setinheritsched(&attr, PTHREAD_EXPLICIT_SCHED);

        // 创建线程
        int ret = pthread_create(&cycle_thread_, &attr, [](void *arg) -> void *
                                 {
            ecmaster* master = static_cast<ecmaster*>(arg);
            master->runCycle();
            return nullptr; }, this);

        if (ret)
        {
            spdlog::error("create pthread failed: {}", strerror(ret));
            pthread_attr_destroy(&attr);
            return false;
        }

        ret = pthread_setname_np(cycle_thread_, "cyclic-rt-");
        if (ret)
        {
            spdlog::warn("failed to set thread name");
        }

        // 清理线程属性
        pthread_attr_destroy(&attr);

        spdlog::info("EtherCAT master started with cycle thread, process data size: {} bytes", process_data_size_);
        return true;
    }
    catch (const std::exception &e)
    {
        spdlog::error("Start error: {}", e.what());
        return false;
    }
}

void ecmaster::stop()
{
    {
        // std::lock_guard<std::mutex> lock(thread_mutex_);
        if (!thread_running_)
        {
            return;
        }
        thread_running_ = false;
    }
    thread_cv_.notify_all();

    // 等待周期线程结束
    if (cycle_thread_)
    {
        pthread_join(cycle_thread_, nullptr);
    }

    // 停止主站
    if (cycle_running_)
    {
        ecrt_master_deactivate(master);
        ecrt_release_master(master);

        process_data_size_ = 0;
        cycle_running_ = false;
        spdlog::info("EtherCAT master stopped");
    }
}

void ecmaster::runCycle()
{
    setRealtimeThreadAttributes();

    uint32_t cycle_time_ns = config_->cycle_time_ns;
    struct timespec wakeupTime;
    struct timespec time;

    // 1. 等待主线程指令
    while (thread_running_ && !send_frames_)
    {
        usleep(100); // 100us 轮询，响应更快
    }
    if (!thread_running_)
        return;

    // 2. 初始化时间基准
    // 获取当前时间
    clock_gettime(CLOCK_MONOTONIC, &wakeupTime);

    if (!cycle_running_)
        cycle_running_ = true;

    while (thread_running_)
    {
        // 第一次执行到这里时，wakeupTime ≈ CurrentTime
        // TIMER_ABSTIME 会发现时间已到或已过，立即返回，不阻塞
        // 之后的循环，wakeupTime 已经是 += cycle_time 后的时间，会正常 sleep
        clock_nanosleep(CLOCK_MONOTONIC, TIMER_ABSTIME, &wakeupTime, NULL);

        // ... 设置应用时间 ...
        ecrt_master_application_time(master, TIMESPEC2NS(wakeupTime));

        // ... 接收 ...
        ecrt_master_receive(master);
        ecrt_domain_process(domain1);

        // ... 业务逻辑 ...
        if (logic_enabled_)
        {
            // 执行回调，处理实际的控制算法
            if (receive_callback_)
                receive_callback_();
            if (cycle_callback_)
                cycle_callback_();
        }

        // ... DC 同步 ...
        if (sync_ref_counter)
        {
            sync_ref_counter--;
        }
        else
        {
            sync_ref_counter = 1;
            clock_gettime(CLOCK_MONOTONIC, &time);
            ecrt_master_sync_reference_clock_to(master, TIMESPEC2NS(time));
        }
        ecrt_master_sync_slave_clocks(master);

        // ... 发送 ...
        ecrt_domain_queue(domain1);
        ecrt_master_send(master);

        // 【关键修改】：在循环末尾计算下一次唤醒时间
        wakeupTime = timespec_add(wakeupTime, {0, cycle_time_ns});
    }
}

ec_slave_config_t *ecmaster::configureSlave(const SlaveConfig &slave_config)
{
    ec_slave_config_t *sc = ecrt_master_slave_config(master,
                                                     slave_config.alias,
                                                     slave_config.position,
                                                     slave_config.vendor_id,
                                                     slave_config.product_code);
    if (!sc)
    {
        spdlog::error("Failed to get slave configuration for slave {}", slave_config.position);
        return nullptr;
    }

    // 如果从站不需要DC，只返回配置句柄
    if (!slave_config.need_dc)
    {
        spdlog::info("Slave {} configured without DC", slave_config.position);
        return sc;
    }
    else
    {
        // 对于需要DC的从站，配置DC设置
        ecrt_slave_config_dc(sc, 0x0300, config_->cycle_time_ns, config_->cycle_time_ns / 3, 0, 0);

        // 第一个需要DC的从站将被设置为参考时钟
        static bool reference_clock_selected = false;
        if (!reference_clock_selected)
        {
            int ret = ecrt_master_select_reference_clock(master, sc);
            if (ret < 0)
            {
                spdlog::error("Failed to select reference clock for slave {}: {}",
                              slave_config.position, strerror(-ret));
                return nullptr;
            }

            reference_clock_selected = true;
            spdlog::info("从站 {} 配置设置为参考时钟, 周期为: {}ns",
                         slave_config.position, config_->cycle_time_ns);
        }
        else
        {
            spdlog::info("从站 {} 配置DC, 偏移值设为: {}ns",
                         slave_config.position, config_->cycle_time_ns / 3);
        }

        return sc;
    }
}

bool ecmaster::try_register_pdo_entry(uint32_t &offset,
                                      uint16_t slave_position,
                                      const PdoEntryInfo &entry_info,
                                      uint16_t slave_alias)
{

    int result = ecrt_slave_config_reg_pdo_entry(slave_configs_.at(slave_position), entry_info.index, entry_info.subindex, domain1, NULL);
    if (result < 0)
    {
        spdlog::error("从站 {} pdo {}-{} 注册失败", slave_position, entry_info.index, entry_info.subindex);
    }
    else
    {
        offset = result;
    }

    // // 确保从站配置存在且索引有效
    // uint32_t vendor_id = 0;
    // uint32_t product_code = 0;

    // if (slave_position < config_->slaves.size()) {
    //     vendor_id = config_->slaves[slave_position].vendor_id;
    //     product_code = config_->slaves[slave_position].product_code;
    // } else {
    //     spdlog::warn("Slave position {} out of config range, using default values", slave_position);
    // }

    // // 创建并填充PDO条目注册信息，使用offset的地址作为指针
    // ec_pdo_entry_reg_t new_entry = {slave_alias, slave_position, vendor_id, product_code, entry_info.index, entry_info.subindex, &offset};
    // pdo_entries.push_back(new_entry);

    // spdlog::info("Registered PDO entry: slave={}, index=0x{:x}, subindex={}, offset={}",
    //              slave_position, entry_info.index, (int)entry_info.subindex, offset);

    return true;
}

void ecmaster::set_config_callback(ConfigCallback callback)
{
    config_callback_ = std::move(callback);
}
void ecmaster::set_receive_callback(ConfigCallback callback)
{
    receive_callback_ = std::move(callback);
}
void ecmaster::set_cycle_callback(ConfigCallback callback)
{
    cycle_callback_ = std::move(callback);
}

void ecmaster::set_test_callback(ConfigCallback callback)
{
    test_callback_ = std::move(callback);
}

void ecmaster::setRealtimeThreadAttributes()
{

    // 1. 锁定内存
    if (mlockall(MCL_CURRENT | MCL_FUTURE) == -1)
    {
        spdlog::warn("实时线程锁定内存失败: {}", strerror(errno));
    }

    // 2. 设置CPU亲和性（绑定到特定CPU核心）
    cpu_set_t cpuset;
    CPU_ZERO(&cpuset);
    CPU_SET(config_->cpu_set, &cpuset); // 绑定到CPU核心0（避免与系统任务冲突）

    if (pthread_setaffinity_np(pthread_self(), sizeof(cpu_set_t), &cpuset) != 0)
    {
        spdlog::warn("设置CPU亲和性失败");
    }

    spdlog::info("实时线程已设置如下属性: SCHED_FIFO, priority=98, CPU={}", config_->cpu_set);

    stack_prefault();
}

void ecmaster::updatePdoEntryAddresses()
{
    if (!domain1_pd)
    {
        spdlog::error("域过程数据不可用");
        return;
    }

    spdlog::info("=== 正在更新PDO条目地址 ===");
    spdlog::info("域数据地址: {}", (void *)domain1_pd);
    size_t domain_size = ecrt_domain_size(domain1);
    spdlog::info("域大小: {}", domain_size);

    // 遍历所有已注册的PDO映射
    for (size_t i = 0; i < pdo_address_mappings_.size(); i++)
    {
        const auto &mapping = pdo_address_mappings_[i];
        uint32_t offset = *(mapping.second); // 获取实际偏移量值

        // spdlog::info("映射 {}: 偏移量={}", i, offset);
        if (offset < domain_size)
        {
            void *address = domain1_pd + offset;
            mapping.first(address); // 设置地址
            // spdlog::info("映射 {}: 偏移量={}, 地址={} [有效]", i, offset, address);
        }
        // if (offset < domain_size) {
        //     void* address = domain1_pd + offset;
        //     mapping.first(address);  // 设置地址
        //     spdlog::info("映射 {}: 偏移量={}, 地址={} [有效]", i, offset, address);
        //     // 比较mode_of_operation相关地址
        //     if (i < pdo_entries.size()) {
        //         const auto& pdo_entry = pdo_entries[i];
        //         spdlog::info("  PDO条目: 从站={}, 索引=0x{:x}, 子索引={}",
        //                     pdo_entry.position, pdo_entry.index, pdo_entry.subindex);

        //         // 检查是否为mode_of_operation (0x6060, subindex 0)
        //         if (pdo_entry.index == 0x6060 && pdo_entry.subindex == 0) {
        //             spdlog::info("  *** 这是一个mode_of_operation条目 ***");

        //             // 与静态偏移量进行比较
        //             if (pdo_entry.position == 0) {
        //                 spdlog::info("  与静态偏移量off_mode_0比较: {}", off_mode_0);
        //                 spdlog::info("  地址差值: {}",
        //                             (char*)address - (char*)(domain1_pd + off_mode_0));
        //             } else if (pdo_entry.position == 1) {
        //                 spdlog::info("  与静态偏移量off_mode_1比较: {}", off_mode_1);
        //                 spdlog::info("  地址差值: {}",
        //                             (char*)address - (char*)(domain1_pd + off_mode_1));
        //             }
        //         }
        //         // 检查是否为mode_of_operation_display (0x6061, subindex 0)
        //         else if (pdo_entry.index == 0x6061 && pdo_entry.subindex == 0) {
        //             spdlog::info("  *** 这是一个mode_of_operation_display条目 ***");

        //             // 与静态偏移量进行比较
        //             if (pdo_entry.position == 0) {
        //                 spdlog::info("  与静态偏移量off_mode_display_0比较: {}", off_mode_display_0);
        //                 spdlog::info("  地址差值: {}",
        //                             (char*)address - (char*)(domain1_pd + off_mode_display_0));
        //             } else if (pdo_entry.position == 1) {
        //                 spdlog::info("  与静态偏移量off_mode_display_1比较: {}", off_mode_display_1);
        //                 spdlog::info("  地址差值: {}",
        //                             (char*)address - (char*)(domain1_pd + off_mode_display_1));
        //             }
        //         }
        //     }
        // } else {
        //     mapping.first(nullptr);
        //     spdlog::info("映射 {}: 偏移量={} [无效 - 超出范围]", i, offset);
        // }
    }

    // 调用show_offset_addr显示所有静态偏移量信息
    // show_offset_addr();
}

void ecmaster::checkMasterState()
{
    ec_master_state_t master_state = {};
    ecrt_master_state(master, &master_state);

    // 总是报告主站状态，便于调试
    spdlog::debug("Master state - Slaves responding: {}, AL states: 0x{:x}, Link: {}",
                  master_state.slaves_responding,
                  static_cast<unsigned int>(master_state.al_states),
                  master_state.link_up ? "up" : "down");

    if (master_state.slaves_responding != master_state_.slaves_responding)
    {
        spdlog::info("{} slave(s) responding", master_state.slaves_responding);
    }

    if (master_state.al_states != master_state_.al_states)
    {
        spdlog::info("Master AL states: 0x{:x}", static_cast<unsigned int>(master_state.al_states));
    }

    if (master_state.link_up != master_state_.link_up)
    {
        spdlog::info("Link is {}", (master_state.link_up ? "up" : "down"));
    }

    master_state_ = master_state;
}

void ecmaster::checkDomainState()
{
    ec_domain_state_t domain_state = {};
    ecrt_domain_state(domain1, &domain_state);

    if (domain_state.working_counter != domain_state_.working_counter)
    {
        spdlog::info("Domain working counter: {}", domain_state.working_counter);
    }

    if (domain_state.wc_state != domain_state_.wc_state)
    {
        std::cout << "Domain state: " << domain_state.wc_state << std::endl;
    }

    domain_state_ = domain_state;
}

void ecmaster::checkSlaveStates()
{
    // 确保slave_states_大小与slave_configs_一致
    if (slave_states_.size() != slave_configs_.size())
    {
        slave_states_.resize(slave_configs_.size());
    }

    for (size_t i = 0; i < slave_configs_.size(); ++i)
    {
        ec_slave_info_t slave_info = {0}; // 正确初始化结构体
        int result = ecrt_master_get_slave(master, i, &slave_info);

        ec_slave_config_state_t slave_state = {};
        ecrt_slave_config_state(slave_configs_[i], &slave_state);

        // 总是报告从站状态，便于调试
        spdlog::debug("Slave {} - AL state: 0x{:x}, Online: {}, Operational: {}",
                      i,
                      static_cast<unsigned int>(slave_state.al_state),
                      slave_state.online ? "Yes" : "No",
                      slave_state.operational ? "Yes" : "No");

        // 如果获取从站信息成功，则输出从站的详细信息和错误信息
        if (result == 0)
        {
            spdlog::debug("Slave {} - Name: {}, Vendor ID: 0x{:x}, Product Code: 0x{:x}, Revision: 0x{:x}",
                          i, slave_info.name, slave_info.vendor_id, slave_info.product_code, slave_info.revision_number);

            // 输出从站的错误信息
            if (slave_info.error_flag != 0)
            {
                spdlog::warn("Slave {} reports AL status error: 0x{:x}", i, static_cast<unsigned int>(slave_state.al_state));
            }
        }
        else
        {
            spdlog::error("Failed to get slave info for slave {}, error: {}", i, result);
        }

        if (slave_state.al_state != slave_states_[i].al_state)
        {
            spdlog::info("Slave {} AL state changed to: 0x{:x}", i, static_cast<unsigned int>(slave_state.al_state));
        }

        if (slave_state.online != slave_states_[i].online)
        {
            spdlog::info("Slave {} is now {}", i, (slave_state.online ? "online" : "offline"));
        }

        if (slave_state.operational != slave_states_[i].operational)
        {
            spdlog::info("Slave {} is now {}", i, (slave_state.operational ? "operational" : "not operational"));
        }

        slave_states_[i] = slave_state;
    }
}

// void ecmaster::show_offset_addr(){

//     // 输出所有PDO条目的偏移地址值
//     spdlog::info("=== PDO条目偏移量值及绝对地址 ===");
//     spdlog::info("域过程数据基地址: {}", (void*)domain1_pd);

//     spdlog::info("从站 0 偏移量和地址:");
//     spdlog::info("  状态字: 偏移量={}, 地址={}", off_status_word_0, (void*)(domain1_pd + off_status_word_0));
//     spdlog::info("  控制字: 偏移量={}, 地址={}", off_control_word_0, (void*)(domain1_pd + off_control_word_0));
//     spdlog::info("  模式: 偏移量={}, 地址={}", off_mode_0, (void*)(domain1_pd + off_mode_0));
//     spdlog::info("  位置: 偏移量={}, 地址={}", off_pos_0, (void*)(domain1_pd + off_pos_0));
//     spdlog::info("  模式显示: 偏移量={}, 地址={}", off_mode_display_0, (void*)(domain1_pd + off_mode_display_0));
//     spdlog::info("  实际位置: 偏移量={}, 地址={}", off_pos_actual_0, (void*)(domain1_pd + off_pos_actual_0));

//     spdlog::info("从站 1 偏移量和地址:");
//     spdlog::info("  状态字: 偏移量={}, 地址={}", off_status_word_1, (void*)(domain1_pd + off_status_word_1));
//     spdlog::info("  控制字: 偏移量={}, 地址={}", off_control_word_1, (void*)(domain1_pd + off_control_word_1));
//     spdlog::info("  模式: 偏移量={}, 地址={}", off_mode_1, (void*)(domain1_pd + off_mode_1));
//     spdlog::info("  位置: 偏移量={}, 地址={}", off_pos_1, (void*)(domain1_pd + off_pos_1));
//     spdlog::info("  模式显示: 偏移量={}, 地址={}", off_mode_display_1, (void*)(domain1_pd + off_mode_display_1));
//     spdlog::info("  实际位置: 偏移量={}, 地址={}", off_pos_actual_1, (void*)(domain1_pd + off_pos_actual_1));
//     spdlog::info("=====================================================");
// }
