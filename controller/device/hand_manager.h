#ifndef HAND_MANAGER_H
#define HAND_MANAGER_H
#include <spdlog/spdlog.h>
#include <yaml-cpp/yaml.h>

#include <array>
#include <atomic>
#include <cmath>

#include "device/basic_struct.h"
#include "device/device.h"


class HandManager {
 private:
  std::array<Hand, MAX_NUM_OF_HANDS> hands_;
  size_t handCount_;
  bool initialized_;

 public:
  HandManager() : handCount_(0), initialized_(false)
  {
    // 初始化手部数组
    for (size_t i = 0; i < MAX_NUM_OF_HANDS; ++i)
    {
      hands_[i] = Hand(static_cast<int>(i), -1);
    }
  }

  /**
   * @brief 从YAML配置文件加载手部配置
   */
  bool loadFromYaml(const std::string& config_path)
  {
    try
    {
      YAML::Node config = YAML::LoadFile(config_path);

      clearHands();

      if (!config["hands"] || !config["hands"].IsSequence())
      {
        // spdlog::info("YAML配置文件中未找到hands节点, 跳过手部配置加载");
        return true;
      }

      const YAML::Node& hands_node = config["hands"];

      if (hands_node.size() > MAX_NUM_OF_HANDS)
      {
        spdlog::error("hands配置数量超过预分配大小: {}", MAX_NUM_OF_HANDS);
        return false;
      }

      for (size_t i = 0; i < hands_node.size(); ++i)
      {
        const YAML::Node& hand_node = hands_node[i];

        int hand_id  = hand_node["hand_id"].as<int>(-1);
        int slave_id = hand_node["slave_id"].as<int>(-1);

        if (hand_id < 0 || hand_id >= static_cast<int>(MAX_NUM_OF_HANDS))
        {
          spdlog::error("无效的hand_id: {}", hand_id);
          return false;
        }

        Hand& hand = hands_[hand_id];
        hand       = Hand(hand_id, slave_id);  // 重新构造
        hand.setValid(true);
        handCount_++;

        spdlog::debug("手部{}处理完成: slave_id={}, handCount_={}", hand_id, slave_id, handCount_);
      }

      // Log all loaded hands
      spdlog::info("成功加载{}个手部配置", handCount_);

      // 详细检查状态
      size_t handCount = 0;
      for (size_t i = 0; i < MAX_NUM_OF_HANDS; ++i)
      {
        if (hands_[i].isValid())
        {
          handCount++;
          spdlog::info("遍历有效手部: 手部 {}: ID={}, SlaveID={}",
                       i,
                       hands_[i].getId(),
                       hands_[i].getSlaveId());
        }
        else
        {
          spdlog::debug("手部索引{}: 无效", i);
        }
      }

      spdlog::info("统计: 手部数量={}, 有效手部数量={}", handCount_, handCount);

      initialized_ = true;
      return true;
    } catch (const YAML::Exception& e)
    {
      spdlog::error("YAML解析错误: {}", e.what());
      return false;
    } catch (const std::exception& e)
    {
      spdlog::error("加载手部时发生未知错误: {}", e.what());
      return false;
    }
  }
  size_t getHandCount() const { return handCount_; }
  bool isInitialized() const { return initialized_; }

  // 通过索引访问手部
  Hand* getHand(size_t index)
  {
    return (index < handCount_ && hands_[index].isValid()) ? &hands_[index] : nullptr;
  }

  const Hand* getHand(size_t index) const
  {
    return (index < handCount_ && hands_[index].isValid()) ? &hands_[index] : nullptr;
  }

  // 通过手部ID查找手部
  Hand* getHandById(int hand_id) { return getHand(static_cast<size_t>(hand_id)); }

  const Hand* getHandById(int hand_id) const { return getHand(static_cast<size_t>(hand_id)); }

  /**
   * @brief 清理所有手部资源
   */
  void clearHands()
  {
    spdlog::debug("开始清理手部数据, 当前handCount_={}", handCount_);
    size_t clearedCount = 0;
    for (size_t i = 0; i < MAX_NUM_OF_HANDS; ++i)
    {
      if (hands_[i].isValid())
      {
        hands_[i].setValid(false);
        clearedCount++;
        spdlog::debug("清理手部索引{}", i);
      }
    }
    handCount_   = 0;
    initialized_ = false;
    spdlog::debug("清理完成，清除了{}个手部, handCount_已重置为0", clearedCount);
  }

  // 遍历有效手部的辅助方法
  template <typename Func>
  void forEachHand(Func func)
  {
    for (size_t i = 0; i < handCount_; ++i)
    {
      if (hands_[i].isValid()) { func(hands_[i], i); }
      else
      {
        // spdlog::trace("跳过无效手部: 索引 {}", i);
      }
    }
  }

  template <typename Func>
  void forEachHand(Func func) const
  {
    for (size_t i = 0; i < handCount_; ++i)
    {
      if (hands_[i].isValid()) { func(hands_[i], i); }
      else
      {
        // spdlog::trace("跳过无效手部: 索引 {}", i);
      }
    }
  }

  void debugHandStatus() const
  {
    spdlog::info("=== 手部状态调试信息 ===");
    for (size_t i = 0; i < handCount_; ++i)
    {
      spdlog::info("手部索引 {}: 有效={}, ID={}, SlaveID={}",
                   i,
                   hands_[i].isValid(),
                   hands_[i].isValid() ? hands_[i].getId() : -1,
                   hands_[i].isValid() ? hands_[i].getSlaveId() : -1);
    }
    spdlog::info("========================");
  }
};
#endif