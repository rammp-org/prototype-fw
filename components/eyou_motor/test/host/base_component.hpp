#pragma once
// host shim: the logger prints only warnings / errors' format strings (no fmt here)
#include <cstdio>
#include <string>
#include <string_view>
namespace espp {
class Logger {
public:
  enum class Verbosity { DEBUG, INFO, WARN, ERROR, NONE };
  struct Config { std::string_view tag; Verbosity level; };
  explicit Logger(std::string_view tag = "") : tag_(tag) {}
  explicit Logger(const Config &c) : tag_(c.tag) {}
  template <typename... A> void debug(const char *, A &&...) const {}
  template <typename... A> void info(const char *, A &&...) const {}
  template <typename... A> void warn(const char *f, A &&...) const { if (!quiet) std::printf("  [W %s] %s\n", tag_.c_str(), f); }
  template <typename... A> void error(const char *f, A &&...) const { if (!quiet) std::printf("  [E %s] %s\n", tag_.c_str(), f); }
  static inline bool quiet = false;
private:
  std::string tag_;
};
class BaseComponent {
protected:
  BaseComponent(std::string_view tag, Logger::Verbosity) : logger_(tag) {}
  Logger logger_;
};
} // namespace espp
