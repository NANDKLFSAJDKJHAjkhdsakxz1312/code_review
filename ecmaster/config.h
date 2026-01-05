#ifndef CONFIG_H
#define CONFIG_H

#include <cstdint>
#include <string>
#include <vector>

struct SlaveConfig {
  uint16_t position;      // 从站位置
  uint16_t alias;         // 从站别名
  uint32_t vendor_id;     // 厂商ID
  uint32_t product_code;  // 产品代码
  std::string name;       // 从站名称（可选）
  bool need_dc;
};

struct MasterConfig {
  uint16_t master_id;      // 主站ID
  uint16_t cpu_set;        // 运行CPU
  uint32_t frequency;      // 运行频率（Hz）
  uint32_t cycle_time_ns;  // 周期时间（纳秒）
  std::vector<SlaveConfig> slaves;  // 简化版从站列表
};

#endif  // CONFIG_H