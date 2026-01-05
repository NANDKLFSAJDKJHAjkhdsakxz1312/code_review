#ifndef CONFIG_PARSER_H
#define CONFIG_PARSER_H

#include <memory>
#include <string>

#include "config.h"

class ConfigParser {
 public:
  static std::unique_ptr<MasterConfig> loadMasterConfigFromFile(const std::string& filename);
  static std::unique_ptr<MasterConfig> loadConfigFromString(const std::string& yaml_str);
};

#endif  // CONFIG_PARSER_H