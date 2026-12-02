#pragma once
// Host stand-in: only the ModuleInfo type BaseModule::module_info() returns.
#include <cstdint>
#include "stream_frame.hpp"
namespace espp {
struct Dispatcher {
  struct ModuleInfo { const char *name; const char *app; const char *description; const char *protocol; uint8_t protocol_version; };
};
} // namespace espp
