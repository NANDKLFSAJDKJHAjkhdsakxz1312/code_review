#include "config_parser.h"
#include "yaml-cpp/yaml.h"
#include <fstream>
#include <sstream>
#include <iostream>
#include <ecrt.h>

// 新增的简化版配置加载函数实现
std::unique_ptr<MasterConfig> ConfigParser::loadMasterConfigFromFile(const std::string &filename)
{
    try
    {
        YAML::Node config = YAML::LoadFile(filename);
        return loadConfigFromString(YAML::Dump(config));
    }
    catch (const YAML::Exception &e)
    {
        std::cerr << "YAML parsing error: " << e.what() << std::endl;
        return nullptr;
    }
}

std::unique_ptr<MasterConfig> ConfigParser::loadConfigFromString(const std::string &yaml_str)
{
    auto config = std::make_unique<MasterConfig>();

    try
    {
        YAML::Node root = YAML::Load(yaml_str);

        // 解析主站配置
        YAML::Node master_node = root["master"];
        if (!master_node)
        {
            std::cerr << "Missing 'master' section in config" << std::endl;
            return nullptr;
        }

        config->master_id = master_node["id"].as<uint16_t>(0);
        config->cpu_set   = master_node["cpu_set"].as<uint16_t>(0);
        config->frequency = master_node["frequency"].as<uint32_t>(100);
        config->cycle_time_ns = 1000000000 / config->frequency;
        //config->log_level = master_node["log_level"].as<std::string>("info");

        // 解析从站配置（仅基本属性）
        YAML::Node slaves_node = root["slaves"];
        if (!slaves_node || !slaves_node.IsSequence())
        {
            std::cerr << "Missing or invalid 'slaves' section in config" << std::endl;
            return nullptr;
        }

        for (size_t i = 0; i < slaves_node.size(); i++)
        {
            SlaveConfig slave;
            YAML::Node slave_node = slaves_node[i];

            slave.position = slave_node["position"].as<uint16_t>();
            slave.alias = slave_node["alias"].as<uint16_t>(0);
            slave.vendor_id = std::stoul(slave_node["vendor_id"].as<std::string>(), nullptr, 0);
            slave.product_code = std::stoul(slave_node["product_code"].as<std::string>(), nullptr, 0);
            slave.name = slave_node["name"].as<std::string>("");
            slave.need_dc = slave_node["need_dc"].as<bool>(false);
            config->slaves.push_back(slave);
        }

        std::cout << "Simple configuration loaded from yaml " << config->slaves.size() << " slave(s)" << std::endl;

        return config;
    }
    catch (const YAML::Exception &e)
    {
        std::cerr << "YAML parsing error: " << e.what() << std::endl;
        return nullptr;
    }
    catch (const std::exception &e)
    {
        std::cerr << "Configuration error: " << e.what() << std::endl;
        return nullptr;
    }
}