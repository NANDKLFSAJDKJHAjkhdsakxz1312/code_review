#ifndef CONFIG_PARSER_H
#define CONFIG_PARSER_H

#include "config.h"
#include <memory>
#include <string>

class ConfigParser
{
public:
    // 新增的简化版配置加载函数
    static std::unique_ptr<MasterConfig> loadMasterConfigFromFile(const std::string &filename);
    static std::unique_ptr<MasterConfig> loadConfigFromString(const std::string &yaml_str);
};

#endif // CONFIG_PARSER_H