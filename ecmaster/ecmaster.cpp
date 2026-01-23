#include "ecmaster.h"

#include <ecrt.h>
#include <pthread.h>
#include <sched.h>
#include <sys/mman.h>
#include <sys/time.h>
#include <unistd.h>

#include <atomic>
#include <cmath>
#include <cstring>
#include <iostream>
#include <map>
#include <vector>

#include "config.h"
#include "config_parser.h"
#include "ec_sdo_api.h"
#include "spdlog/spdlog.h"

// 宏定义保持不变
#define NSEC_PER_SEC   (1000000000)
#define TIMESPEC2NS(T) ((uint64_t)(T).tv_sec * NSEC_PER_SEC + (T).tv_nsec)

struct PdoRequest {
  void** addr_ptr;  // 用户数据指针的地址
  uint16_t index;
  uint8_t subindex;
  uint8_t bit_length;
  bool is_TX;  // true=Tx, false=Rx
  uint16_t alias;
};
// ---------------------------------------------------------
struct MasterImpl {
  // --- 成员变量 (保持原名，不需要加 m_ 前缀) ---
  std::unique_ptr<MasterConfig> config_;

  ec_master_t* master             = nullptr;
  ec_master_state_t master_state  = {};
  ec_domain_t* domain1            = nullptr;
  ec_domain_state_t domain1_state = {};
  uint8_t* domain1_pd             = nullptr;
  size_t process_data_size_       = 0;

  bool initialized_     = false;
  bool cycle_running_   = false;
  uint64_t cycle_count_ = 0;

  // 状态缓存
  ec_master_state_t master_state_ = {};
  ec_domain_state_t domain_state_ = {};
  std::vector<ec_slave_config_state_t> slave_states_;
  std::vector<ec_slave_config_t*> slave_configs_;

  // 回调
  ecmaster::ConfigCallback config_callback_;
  ecmaster::ConfigCallback receive_callback_;
  ecmaster::ConfigCallback cycle_callback_;
  ecmaster::ConfigCallback test_callback_;

  // PDO 注册
  std::vector<ec_pdo_entry_reg_t> pdo_entries;
  std::map<uint16_t, std::vector<PdoRequest>> slave_pdo_requests_;
  // 地址映射: 存储 lambda 和 offset 指针
  std::vector<std::pair<std::function<void(void*)>, std::shared_ptr<uint32_t>>> pdo_address_mappings_;

  // SDO 列表
  std::vector<EcApi::SdoBase*> registered_sdos_;

  // 线程控制
  pthread_t cycle_thread_ = 0;
  std::atomic<bool> thread_running_{false};
  std::atomic<bool> send_frames_{false};
  std::atomic<bool> logic_enabled_{false};

  // --- 构造函数 ---
  explicit MasterImpl(std::unique_ptr<MasterConfig> config) : config_(std::move(config)) {}

  ~MasterImpl()
  {
    // 资源释放逻辑
    if (master) ecrt_release_master(master);
  }

  // --- 内部帮助函数 (直接从你原来的 private 函数搬过来) ---

  void stack_prefault(void)
  {
    unsigned char dummy[8 * 1024];
    memset(dummy, 0, 8 * 1024);
  }

  struct timespec timespec_add(struct timespec time1, struct timespec time2)
  {
    struct timespec result;
    if ((time1.tv_nsec + time2.tv_nsec) >= NSEC_PER_SEC)
    {
      result.tv_sec  = time1.tv_sec + time2.tv_sec + 1;
      result.tv_nsec = time1.tv_nsec + time2.tv_nsec - NSEC_PER_SEC;
    }
    else
    {
      result.tv_sec  = time1.tv_sec + time2.tv_sec;
      result.tv_nsec = time1.tv_nsec + time2.tv_nsec;
    }
    return result;
  }

  // 原来的 configureSlave
  ec_slave_config_t* configureSlave(const SlaveConfig& slave_config)
  {
    ec_slave_config_t* sc = ecrt_master_slave_config(master,
                                                     slave_config.alias,
                                                     slave_config.position,
                                                     slave_config.vendor_id,
                                                     slave_config.product_code);
    if (!sc)
    {
      spdlog::error("Failed to get slave configuration for slave {}", slave_config.position);
      return nullptr;
    }

    if (!slave_config.need_dc)
    {
      spdlog::info("Slave {} configured without DC", slave_config.position);
      return sc;
    }
    else
    {
      ecrt_slave_config_dc(sc, 0x0300, config_->cycle_time_ns, config_->cycle_time_ns / 3, 0, 0);

      // 简单的参考时钟逻辑
      static bool reference_clock_selected = false;
      if (!reference_clock_selected)
      {
        if (ecrt_master_select_reference_clock(master, sc) < 0)
        {
          spdlog::error("Failed to select reference clock");
          return nullptr;
        }
        reference_clock_selected = true;
      }
      return sc;
    }
  }

  // 原来的 checkMasterState
  void checkMasterState()
  {
    ec_master_state_t ms = {};
    ecrt_master_state(master, &ms);

    if (ms.slaves_responding != master_state_.slaves_responding)
      spdlog::info("{} slave(s) responding", ms.slaves_responding);
    master_state_ = ms;
  }

  void checkDomainState()
  {
    ec_domain_state_t ds = {};
    ecrt_domain_state(domain1, &ds);
    if (ds.working_counter != domain_state_.working_counter)
      spdlog::info("Domain working counter: {}", ds.working_counter);
    domain_state_ = ds;
  }

  // 原来的 updatePdoEntryAddresses
  void updatePdoEntryAddresses()
  {
    if (!domain1_pd) return;
    size_t domain_size = ecrt_domain_size(domain1);

    for (const auto& mapping : pdo_address_mappings_)
    {
      uint32_t offset = *(mapping.second);
      if (offset < domain_size)
      {
        mapping.first(domain1_pd + offset);
      }
    }
  }

  // 原来的 setRealtimeThreadAttributes
  void setRealtimeThreadAttributes()
  {
    if (mlockall(MCL_CURRENT | MCL_FUTURE) == -1) spdlog::warn("mlockall failed");

    cpu_set_t cpuset;
    CPU_ZERO(&cpuset);
    CPU_SET(config_->cpu_set, &cpuset);
    if (pthread_setaffinity_np(pthread_self(), sizeof(cpu_set_t), &cpuset) != 0)
      spdlog::warn("Set affinity failed");

    stack_prefault();
  }

  // --- 核心逻辑 runCycle (逻辑完全不变) ---
  void runCycle()
  {
    setRealtimeThreadAttributes();
    uint32_t cycle_time_ns = config_->cycle_time_ns;
    struct timespec wakeupTime;
    struct timespec time;

    while (thread_running_ && !send_frames_)
    {
      usleep(100);
    }
    if (!thread_running_) return;

    clock_gettime(CLOCK_MONOTONIC, &wakeupTime);
    cycle_running_ = true;

    while (thread_running_)
    {
      wakeupTime = timespec_add(wakeupTime, {0, (long)cycle_time_ns});
      clock_nanosleep(CLOCK_MONOTONIC, TIMER_ABSTIME, &wakeupTime, NULL);

      ecrt_master_application_time(master, TIMESPEC2NS(wakeupTime));

      ecrt_master_receive(master);
      ecrt_domain_process(domain1);

      checkDomainState();  // 可选：放在这里或分频执行
      if (cycle_count_ % 1000 == 0) checkMasterState();

      // SDO 更新
      for (auto* sdo : registered_sdos_)
      {
        sdo->update();
      }

      // 业务回调
      if (logic_enabled_)
      {
        if (receive_callback_) receive_callback_();
        if (cycle_callback_) cycle_callback_();  // 假设传参数口径调整或绑定了
      }

      // DC 同步
      static unsigned int sync_ref_counter = 0;
      if (sync_ref_counter++ >= 2)
      {
        sync_ref_counter = 0;
        clock_gettime(CLOCK_MONOTONIC, &time);
        ecrt_master_sync_reference_clock_to(master, TIMESPEC2NS(time));
      }
      ecrt_master_sync_slave_clocks(master);

      ecrt_domain_queue(domain1);
      ecrt_master_send(master);

      cycle_count_++;
    }
    cycle_running_ = false;
  }

  // --- 静态线程入口 ---
  static void* thread_entry(void* arg)
  {
    static_cast<MasterImpl*>(arg)->runCycle();
    return nullptr;
  }

  void configure_dynamic_pdos()
  {
    if (slave_pdo_requests_.empty()) return;

    for (auto& [slave_pos, requests] : slave_pdo_requests_)
    {
      if (slave_pos >= slave_configs_.size()) continue;

      std::vector<ec_pdo_entry_info_t> entries_rx;
      std::vector<ec_pdo_entry_info_t> entries_tx;

      // 简单去重 (key = index<<8 | subindex)
      std::vector<uint32_t> mapped_keys;
      auto is_mapped = [&](uint16_t idx, uint8_t sub) {
        uint32_t key = (idx << 8) | sub;
        for (auto k : mapped_keys)
          if (k == key) return true;
        mapped_keys.push_back(key);
        return false;
      };

      // 1. 分类 Rx/Tx 并构建 Entry 数组
      for (const auto& req : requests)
      {
        if (is_mapped(req.index, req.subindex)) continue;

        ec_pdo_entry_info_t entry;
        entry.index      = req.index;
        entry.subindex   = req.subindex;
        entry.bit_length = req.bit_length;

        if (req.is_TX)
          entries_tx.push_back(entry);
        else
          entries_rx.push_back(entry);
      }

      // 2. 构建 PDO 信息
      // 注意：这里使用局部 vector 是安全的，因为 ecrt_slave_config_pdos 会拷贝数据
      std::vector<ec_pdo_info_t> pdos_rx, pdos_tx;

      if (!entries_rx.empty())
      {
        ec_pdo_info_t pdo = {0x1600, (unsigned int)entries_rx.size(), entries_rx.data()};
        pdos_rx.push_back(pdo);
      }
      if (!entries_tx.empty())
      {
        ec_pdo_info_t pdo = {0x1A00, (unsigned int)entries_tx.size(), entries_tx.data()};
        pdos_tx.push_back(pdo);
      }

      // 3. 构建 Sync Manager
      ec_sync_info_t syncs[] = {{0, EC_DIR_OUTPUT, 0, NULL, EC_WD_DISABLE},
                                {1, EC_DIR_INPUT, 0, NULL, EC_WD_DISABLE},
                                {2,
                                 EC_DIR_OUTPUT,
                                 (unsigned int)pdos_rx.size(),
                                 pdos_rx.empty() ? NULL : pdos_rx.data(),
                                 EC_WD_ENABLE},
                                {3,
                                 EC_DIR_INPUT,
                                 (unsigned int)pdos_tx.size(),
                                 pdos_tx.empty() ? NULL : pdos_tx.data(),
                                 EC_WD_ENABLE},
                                {0xff}};

      // 4. 应用配置 (覆盖默认 XML 配置)
      if (ecrt_slave_config_pdos(slave_configs_[slave_pos], EC_END, syncs) != 0)
      {
        spdlog::error("Failed to configure dynamic PDOs for slave {}", slave_pos);
      }

      // 5. 正式注册获取 Offset (这是原来 register_internal 做的事)
      for (auto& req : requests)
      {
        int ret = ecrt_slave_config_reg_pdo_entry(slave_configs_[slave_pos],
                                                  req.index,
                                                  req.subindex,
                                                  domain1,
                                                  NULL);

        if (ret < 0)
        {
          spdlog::error("Failed to register PDO entry 0x{:04x}:{:02x}", req.index, req.subindex);
          continue;
        }

        uint32_t offset     = ret;
        auto offset_val_ptr = std::make_shared<uint32_t>(offset);

        // 添加到地址更新列表 (runCycle前会调用 updatePdoEntryAddresses)
        pdo_address_mappings_.push_back(
            {[user_ptr = req.addr_ptr](void* calculated_addr) { *user_ptr = calculated_addr; },
             offset_val_ptr});
      }
    }
    spdlog::info("Dynamic PDO configuration completed.");
  }
};

// 1. 构造与析构
// 必须在 cpp 中 new 出 Impl
ecmaster::ecmaster(std::unique_ptr<MasterConfig> config) : m_pImpl(new MasterImpl(std::move(config)))
{
  spdlog::info("ECMaster created (Hidden Impl)");
}

ecmaster::~ecmaster()
{
  stop();                                    // 确保线程停止
  delete static_cast<MasterImpl*>(m_pImpl);  // 释放 Impl
  spdlog::info("ECMaster destroyed");
}
// 2. 初始化
bool ecmaster::initialize()
{
  auto& m = *static_cast<MasterImpl*>(m_pImpl);  // 引用简化书写

  if (m.initialized_) return true;

  m.master = ecrt_request_master(m.config_->master_id);
  if (!m.master) return false;

  m.domain1 = ecrt_master_create_domain(m.master);
  if (!m.domain1) return false;

  // 配置从站
  for (const auto& slave_config : m.config_->slaves)
  {
    ec_slave_config_t* sc = m.configureSlave(slave_config);
    if (!sc) return false;
    m.slave_configs_.push_back(sc);
  }

  m.initialized_ = true;
  return true;
}

// 3. 启动
bool ecmaster::start()
{
  auto& m = *static_cast<MasterImpl*>(m_pImpl);

  if (!m.initialized_) return false;

  m.thread_running_ = true;
  m.send_frames_    = false;
  m.logic_enabled_  = false;

  // 启动线程
  pthread_attr_t attr;
  struct sched_param param;
  pthread_attr_init(&attr);
  param.sched_priority = 98;
  pthread_attr_setschedpolicy(&attr, SCHED_FIFO);
  pthread_attr_setschedparam(&attr, &param);
  pthread_attr_setinheritsched(&attr, PTHREAD_EXPLICIT_SCHED);

  // 【注意】这里传入 m_pImpl 指针
  int ret = pthread_create(&m.cycle_thread_, &attr, MasterImpl::thread_entry, m_pImpl);
  if (ret != 0)
  {
    spdlog::error("Failed to create thread");
    return false;
  }

  usleep(10000);

  // 注册回调
  if (m.config_callback_)
  {
    spdlog::info("Executing config callback...");
    m.config_callback_();
  }
  m.configure_dynamic_pdos();
  // // 注册 PDO
  // if (!m.pdo_entries.empty())
  // {
  //   ec_pdo_entry_reg_t terminator = {};
  //   m.pdo_entries.push_back(terminator);
  //   if (ecrt_domain_reg_pdo_entry_list(m.domain1, m.pdo_entries.data()))
  //   {
  //     spdlog::error("PDO registration failed");
  //     return false;
  //   }
  // }

  // 激活主站
  if (ecrt_master_activate(m.master) < 0) return false;

  m.domain1_pd = ecrt_domain_data(m.domain1);
  if (!m.domain1_pd) return false;

  m.send_frames_ = true;  // 开始发包

  // 地址映射
  m.process_data_size_ = ecrt_domain_size(m.domain1);
  m.updatePdoEntryAddresses();

  m.logic_enabled_ = true;  // 开启逻辑
  return true;
}

// 4. 停止
void ecmaster::stop()
{
  auto& m = *static_cast<MasterImpl*>(m_pImpl);

  m.thread_running_ = false;
  if (m.cycle_thread_)
  {
    pthread_join(m.cycle_thread_, nullptr);
    m.cycle_thread_ = 0;
  }

  if (m.cycle_running_)
  {
    ecrt_master_deactivate(m.master);
    m.cycle_running_ = false;
  }
}

// 5. 状态获取
bool ecmaster::isRunning() const
{
  return static_cast<MasterImpl*>(m_pImpl)->cycle_running_;
}
uint64_t ecmaster::getCycleCount() const
{
  return static_cast<MasterImpl*>(m_pImpl)->cycle_count_;
}
size_t ecmaster::getProcessDataSize() const
{
  return static_cast<MasterImpl*>(m_pImpl)->process_data_size_;
}

// 6. 回调设置
void ecmaster::set_config_callback(ConfigCallback cb)
{
  static_cast<MasterImpl*>(m_pImpl)->config_callback_ = cb;
}
void ecmaster::set_receive_callback(ConfigCallback cb)
{
  static_cast<MasterImpl*>(m_pImpl)->receive_callback_ = cb;
}
void ecmaster::set_cycle_callback(ConfigCallback cb)
{
  static_cast<MasterImpl*>(m_pImpl)->cycle_callback_ = cb;
}
void ecmaster::set_test_callback(ConfigCallback cb)
{
  static_cast<MasterImpl*>(m_pImpl)->test_callback_ = cb;
}

// 7. 【关键】PDO 注册内部实现 (无模板)
// 【修改】实现延迟注册
bool ecmaster::register_pdo_internal(void** addr_ptr,
                                     uint16_t slave_pos,
                                     const PdoEntryInfo& info,
                                     bool is_TX,
                                     uint16_t alias)
{
  auto& m = *static_cast<MasterImpl*>(m_pImpl);

  if (slave_pos >= m.slave_configs_.size()) return false;

  // 仅记录请求，不立即操作
  PdoRequest req;
  req.addr_ptr   = addr_ptr;
  req.index      = info.index;
  req.subindex   = info.subindex;
  req.bit_length = info.bit_length;
  req.is_TX      = is_TX;
  req.alias      = alias;

  m.slave_pdo_requests_[slave_pos].push_back(req);

  return true;
}
// 8. 【关键】SDO 绑定内部实现 (无模板)
bool ecmaster::bind_sdo_internal(EcApi::SdoBase& sdo,
                                 uint16_t slave_pos,
                                 uint16_t index,
                                 uint8_t subindex,
                                 size_t size)
{
  auto& m = *static_cast<MasterImpl*>(m_pImpl);

  if (!m.master || slave_pos >= m.slave_configs_.size()) return false;

  ec_slave_config_t* sc = m.slave_configs_[slave_pos];
  // 使用传入的 size
  ec_sdo_request_t* req = ecrt_slave_config_create_sdo_request(sc, index, subindex, size);

  if (!req)
  {
    spdlog::error("SDO creation failed");
    return false;
  }

  sdo.bind_handle(req);  // SdoBase 只能看到 void* 或者 struct ec_sdo_request*
  m.registered_sdos_.push_back(&sdo);

  return true;
}

std::unique_ptr<MasterConfig> ecmaster::loadConfig(const std::string& filepath)
{
  // 调用你内部隐藏的 ConfigParser
  return ConfigParser::loadMasterConfigFromFile(filepath);
}