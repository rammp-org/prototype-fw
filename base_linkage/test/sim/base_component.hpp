#pragma once
// Host stand-in for espp::BaseComponent / espp::Logger (simulation tests only).
#include <cstdio>
#include <format>
#include <string>
#include <vector>

namespace espp {
class Logger {
public:
  enum class Verbosity { DEBUG, INFO, WARN, ERROR, NONE };
  explicit Logger(const char *tag = "") : tag_(tag) {}
  template <typename... A> void info(std::format_string<A...> f, A &&...a) { log("I", std::format(f, std::forward<A>(a)...)); }
  template <typename... A> void warn(std::format_string<A...> f, A &&...a) { log("W", std::format(f, std::forward<A>(a)...)); }
  template <typename... A> void error(std::format_string<A...> f, A &&...a) { log("E", std::format(f, std::forward<A>(a)...)); }
  static inline std::vector<std::string> history; ///< every line, for assertions
  static inline bool quiet = true;
private:
  void log(const char *lvl, const std::string &s) {
    history.push_back(std::string(lvl) + " " + tag_ + ": " + s);
    if (!quiet) std::printf("%s %s: %s\n", lvl, tag_.c_str(), s.c_str());
  }
  std::string tag_;
};
class BaseComponent {
public:
  BaseComponent(const char *tag, Logger::Verbosity) : logger_(tag) {}
protected:
  Logger logger_;
};
} // namespace espp
