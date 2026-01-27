#pragma once

#include <yaml-cpp/yaml.h>
#include <string>
#include <iostream>
#include <filesystem>

namespace config {

enum whichYaml { Master = 0, Device = 1 };

enum class CurrentArmMode { kDualArm, kLeftArmOnly, kRightArmOnly };

inline std::string getConfig(whichYaml which_yaml, const std::string &config_file = "../config/config.yaml")
{
  YAML::Node root = YAML::LoadFile(config_file);
  int current     = root["current_config"].as<int>();

  for (const auto &node : root["config"])
  {
    if (node["idx"].as<int>() == current)
    {
      std::string file_path = std::filesystem::path(config_file).parent_path().string() + "/";
      
      if (which_yaml == whichYaml::Master)
      {
        std::string master_path = file_path + node["config_master_dir"].as<std::string>();
        std::cout << "\nMaster: " << master_path << "\n";
        return master_path;
      }
      else if (which_yaml == whichYaml::Device)
      {
        std::string slave_path = file_path + node["config_device_dir"].as<std::string>();
        std::cout << "\nSlave: " << slave_path << "\n";
        return slave_path;
      }
    }
  }
  throw std::runtime_error("No matching config found for current_config: " + std::to_string(current));
}

inline std::string getConfigAuto(whichYaml which_yaml, CurrentArmMode arm_mode, const std::string &config_file = "../config/config.yaml")
{
  YAML::Node root = YAML::LoadFile(config_file);
  int current = static_cast<int>(arm_mode) + 1;
  // printf("current:%d\n",current);

  for (const auto &node : root["config"])
  {
    if (node["idx"].as<int>() == current)
    {
      std::string file_path = std::filesystem::path(config_file).parent_path().string() + "/";
      
      if (which_yaml == whichYaml::Master)
      {
        std::string master_path = file_path + node["config_master_dir"].as<std::string>();
        std::cout << "\nMaster: " << master_path << "\n";
        return master_path;
      }
      else if (which_yaml == whichYaml::Device)
      {
        std::string slave_path = file_path + node["config_device_dir"].as<std::string>();
        std::cout << "\nSlave: " << slave_path << "\n";
        return slave_path;
      }
    }
  }
  throw std::runtime_error("No matching config found for current_config: " + std::to_string(current));
}

inline std::string getMasterConfig()
{
  return getConfig(whichYaml::Master);
}

inline std::string getDeviceConfig()
{
  return getConfig(whichYaml::Device);
}

inline std::string getMasterConfig(CurrentArmMode mode)
{
  return getConfigAuto(whichYaml::Master, mode);
}

inline std::string getDeviceConfig(CurrentArmMode mode)
{
  return getConfigAuto(whichYaml::Device, mode);
}

}  // namespace config