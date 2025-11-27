#pragma once

#include <cstdio>
#include <string>

namespace controller {

inline void error_message(const char* message) {
  printf("\033[31m[ERRO] %s\033[0m\n", message);
}

inline void warning_message(const char* message) {
  printf("\033[33m[WARN] %s\033[0m\n", message);
}

inline void info_message(const char* message) {
  printf("[INFO] %s\n", message);
}

}  // namespace controller