#pragma once
#include "dh8.h"

namespace dh8 {
enum LogLevel { LOGL_ERROR = 1, LOGL_WARN = 2, LOGL_INFO = 3, LOGL_DEBUG = 4, LOGL_TRACE = 5 };
void logx(int level, const char *cat, const char *fmt, ...);
void log_context(const char *system_name);   // the system now running (nullptr = none); cheap, exe only
}  // namespace dh8

#if defined(DH8_BRIDGE)
#define DH8_DBG(cat, ...) ::dh8::logx(::dh8::LOGL_DEBUG, cat, __VA_ARGS__)
#define DH8_DBG_RL(sec, cat, ...)                                                       \
  do {                                                                                   \
    static double dh8_rl_last_ = -1e9;                                                  \
    double dh8_rl_now_ = ::dh8::run_time();                                            \
    if (dh8_rl_now_ - dh8_rl_last_ >= (sec) || dh8_rl_now_ < dh8_rl_last_) {         \
      dh8_rl_last_ = dh8_rl_now_;                                                      \
      ::dh8::logx(::dh8::LOGL_DEBUG, cat, __VA_ARGS__);                                \
    }                                                                                    \
  } while (0)
#else
#define DH8_DBG(cat, ...) do { } while (0)
#define DH8_DBG_RL(sec, cat, ...) do { } while (0)
#endif
