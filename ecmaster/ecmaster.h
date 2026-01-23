#pragma once

#if defined(_WIN32) || defined(__CYGWIN__)
  #ifdef ZDL_IGH_LIB // 编译库时定义这个宏
    #define EC_API __declspec(dllexport)
  #else
    #define EC_API __declspec(dllimport)
  #endif
#else
  #define EC_API __attribute__((visibility("default")))
#endif

#include <functional>
#include <memory>
#include <string>
#include <vector>

#include "config.h"
#include "ec_sdo_api.h" 

struct MasterImpl;


class EC_API ecmaster {
 public:
  explicit ecmaster(std::unique_ptr<MasterConfig> config);
  ~ecmaster();


  bool initialize();
  bool start();
  void stop();
  bool isRunning() const;
  uint64_t getCycleCount() const;
  size_t getProcessDataSize() const;

  using CycleCallback  = std::function<void(uint8_t *, size_t, uint64_t)>;
  using ConfigCallback = std::function<void()>;
  void set_config_callback(ConfigCallback callback);
  void set_receive_callback(ConfigCallback callback);
  void set_cycle_callback(ConfigCallback callback);
  void set_test_callback(ConfigCallback callback);

  struct PdoEntryInfo {
    uint16_t index;
    uint8_t subindex;
    uint8_t bit_length = 0;
  };

 static std::unique_ptr<MasterConfig> loadConfig(const std::string& filepath);


  template <typename T>
  bool try_register_pdo_entry(T *&addr, uint16_t slave_position, const PdoEntryInfo &entry_info,
                              uint16_t slave_alias = 0)
  {

    return register_pdo_internal((void **)&addr, slave_position, entry_info, slave_alias, sizeof(T));
  }

  template <typename T>
  bool bind_sdo(EcApi::Sdo<T> &sdo, uint16_t slave_position, uint16_t index, uint8_t subindex)
  {

    return bind_sdo_internal(static_cast<EcApi::SdoBase &>(sdo), slave_position, index, subindex, sizeof(T));
  }

 private:

  MasterImpl *m_pImpl;

  bool register_pdo_internal(void **addr_ptr, uint16_t slave_pos, const PdoEntryInfo &info, uint16_t alias,
                             size_t size);
  bool bind_sdo_internal(EcApi::SdoBase &sdo, uint16_t slave_pos, uint16_t index, uint8_t subindex, size_t size);
};

