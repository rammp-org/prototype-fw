#pragma once
// Host-test stand-ins for the espp pieces SeatSwivel uses (logger, BaseComponent).
#include <cstdio>
#include <format>
#include <string>
#include <string_view>
namespace espp {
class Logger {
public:
  enum class Verbosity { DEBUG, INFO, WARN, ERROR, NONE };
  explicit Logger(std::string_view tag = "") : tag_(tag) {}
  template <typename... Args> void debug(std::format_string<Args...>, Args &&...) {}
  template <typename... Args> void info(std::format_string<Args...> f, Args &&...a) { out("I", std::format(f, std::forward<Args>(a)...)); }
  template <typename... Args> void warn(std::format_string<Args...> f, Args &&...a) { out("W", std::format(f, std::forward<Args>(a)...)); }
  template <typename... Args> void warn_rate_limited(std::format_string<Args...> f, Args &&...a) { out("W", std::format(f, std::forward<Args>(a)...)); }
  template <typename... Args> void error(std::format_string<Args...> f, Args &&...a) { out("E", std::format(f, std::forward<Args>(a)...)); }
  static inline bool quiet = false;
private:
  void out(const char *lvl, const std::string &s) { if (!quiet) std::printf("  [%s %s] %s\n", lvl, tag_.c_str(), s.c_str()); }
  std::string tag_;
};
class BaseComponent {
protected:
  BaseComponent(std::string_view tag, Logger::Verbosity) : logger_(tag) {}
  Logger logger_;
};
} // namespace espp
