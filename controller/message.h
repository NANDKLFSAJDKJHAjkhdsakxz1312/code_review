#pragma once

#include <cstdio>
#include <string>

namespace controller {

#define RED    "\033[1;31m"
#define YELLOW "\033[1;33m"
#define BLUE   "\033[1;34m"
#define RESET  "\033[0m"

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