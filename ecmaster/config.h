#ifndef CONFIG_H
#define CONFIG_H

#include <cstdint>
#include <vector>
#include <string>

// // PDO条目配置
// struct PdoEntry
// {
//     uint16_t index;     // PDO索引
//     uint8_t subindex;   // 子索引
//     uint8_t bit_length; // 位长度
//     uint32_t *offset;   // 偏移量指针
//     std::string name;   // 条目名称（可选）
// };

// // PDO信息配置
// struct PdoInfo
// {
//     uint16_t index;          // PDO索引
//     uint8_t pdo_entries_num; // PDO条目数量
//     uint16_t head_index;     // 头索引
//     std::string name;        // PDO名称（可选）
// };

// // Sync Manager配置
// struct SyncInfo
// {
//     uint8_t index;         // Sync Manager索引
//     std::string direction; // 方向 ("EC_DIR_OUTPUT"/"EC_DIR_INPUT")
//     uint8_t pdo_num;       // PDO数量
//     u_int8_t head_index;   // 头索引 ("NULL" 或数字)
//     std::string watchdog;  // 看门狗 ("EC_WD_ENABLE"/"EC_WD_DISABLE")
//     std::string name;      // 名称（可选）
// };

// 简化版从站配置（仅包含基本属性）
struct SlaveConfig
{
    uint16_t position;     // 从站位置
    uint16_t alias;        // 从站别名
    uint32_t vendor_id;    // 厂商ID
    uint32_t product_code; // 产品代码
    std::string name;      // 从站名称（可选）
    bool need_dc;
};

// 简化版主站配置（使用简化版从站配置）
struct MasterConfig
{
    uint16_t master_id;     // 主站ID
    uint16_t cpu_set;       // 运行CPU
    uint32_t frequency;     // 运行频率（Hz）
    uint32_t cycle_time_ns; // 周期时间（纳秒）
    // std::string log_level;           // 日志级别
    std::vector<SlaveConfig> slaves; // 简化版从站列表
};

#endif // CONFIG_H