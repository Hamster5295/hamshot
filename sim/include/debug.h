#pragma once

#include <cstdio>

#define ANSI_FG_RED "\33[1;31m"
#define ANSI_FG_GREEN "\33[1;32m"
#define ANSI_FG_YELLOW "\33[1;33m"
#define ANSI_FG_CYAN "\33[1;36m"
#define ANSI_NONE "\33[0m"

#define INFO(msg, ...)                                                         \
  std::printf(ANSI_FG_CYAN "[I] " ANSI_NONE msg "\n", ##__VA_ARGS__)
#define WARN(msg, ...)                                                         \
  std::printf(ANSI_FG_YELLOW "[W] " ANSI_NONE msg "\n", ##__VA_ARGS__)
#define ERR(msg, ...)                                                          \
  std::printf(ANSI_FG_RED "[E] " ANSI_NONE msg "\n", ##__VA_ARGS__)
