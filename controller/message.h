#pragma once

#include <cstdio>
#include <string>
#include <array>

namespace controller {

#define RED    "\033[1;31m"
#define YELLOW "\033[1;33m"
#define BLUE   "\033[1;34m"
#define RESET  "\033[0m"

inline void error_message(const char *message)
{
  printf("\033[31m[ERRO] %s\033[0m\n", message);
}

inline void warning_message(const char *message)
{
  printf("\033[33m[WARN] %s\033[0m\n", message);
}

inline void info_message(const char *message)
{
  printf("[INFO] %s\n", message);
}

inline void print_array(const std::array<double, 7> &array)
{
  for (auto i = 0; i < 7; ++i)
  {
    printf("%.3f ", array.at(i));
  }
  printf("\n");
}

}  // namespace controller