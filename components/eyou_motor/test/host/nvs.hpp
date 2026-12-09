// Host shim for group_brake_host_test (components/eyou_motor/test/run_host_test.sh).
#pragma once
#include <map>
#include <string>
#include <system_error>
namespace espp {
// In-memory NVS for host tests (shared by every instance, like the flash).
class Nvs {
public:
  static inline std::map<std::string, int32_t> store;
  void init(std::error_code &) {}
  template <typename T> void set_var(const char *ns, const std::string &key, T v, std::error_code &) { store[std::string(ns) + "/" + key] = static_cast<int32_t>(v); }
  template <typename T> void get_var(const char *ns, const std::string &key, T &v, std::error_code &ec) {
    auto it = store.find(std::string(ns) + "/" + key);
    if (it == store.end()) { ec = std::make_error_code(std::errc::no_such_file_or_directory); return; }
    v = static_cast<T>(it->second);
  }
};
} // namespace espp
