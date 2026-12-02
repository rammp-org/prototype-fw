// Host-side test for the base-linkage wire protocol helpers (base_protocol.hpp)
// against the real espp stream_frame codec. Run via run_host_tests.sh.

#include <cmath>
#include <cstdio>
#include <string>

#include "base_protocol.hpp"

namespace proto = base_proto;

namespace {
int failures = 0;
void check(bool ok, const char *what) {
  if (!ok) {
    ++failures;
    std::printf("FAIL: %s\n", what);
  }
}
proto::stream::Frame parse_one(const std::vector<uint8_t> &bytes, const char *what) {
  proto::stream::StreamParser parser;
  const auto frames = parser.feed(bytes);
  check(frames.size() == 1, what);
  return frames.empty() ? proto::stream::Frame{} : frames.front();
}
} // namespace

int main() {
  { // a request: reply flag clear, payload round trip (MOVE_MID: u8 side, f32 a1, f32 a2)
    std::vector<uint8_t> payload{1};
    proto::put_f32(payload, 195.0f);
    proto::put_f32(payload, -15.0f);
    const auto f = parse_one(proto::build(proto::Msg::MoveMid, payload), "MOVE_MID parses");
    check(f.module == proto::kModule && f.module == 8, "module 8");
    check(f.type == 0x17 && !f.is_reply(), "MOVE_MID is a request");
    check(f.payload.size() == 9 && proto::get_u8_at(f.payload, 0) == 1 &&
              proto::get_f32_at(f.payload, 1) == 195.0f && proto::get_f32_at(f.payload, 5) == -15.0f,
          "MOVE_MID round trip");
  }
  { // telemetry is a reply type
    const auto f = parse_one(proto::build(proto::Msg::Telemetry, {}), "TELEMETRY parses");
    check(f.is_reply() && f.type == 0x94, "TELEMETRY is a reply");
  }
  { // OK / ERROR carry the request type first
    const auto ok = parse_one(proto::make_ok(proto::Msg::Jog, 7), "OK parses");
    check(ok.type == 0x81 && ok.payload.size() == 5 && ok.payload[0] == 0x15 &&
              proto::get_u32(std::span<const uint8_t>(ok.payload).subspan(1)) == 7,
          "OK payload");
    const auto err = parse_one(proto::make_error(proto::Msg::MoveCorner, 34, "refused"), "ERROR parses");
    check(err.type == 0x82 && err.payload[0] == 0x16 &&
              std::string(err.payload.begin() + 5, err.payload.end()) == "refused",
          "ERROR payload");
  }
  { // NaN survives (uncalibrated model angles are sent as NaN)
    std::vector<uint8_t> p;
    proto::put_f32(p, NAN);
    check(std::isnan(*proto::get_f32_at(p, 0)), "NaN round trip");
  }
  { // strings are u8-length prefixed and truncated to 255
    std::vector<uint8_t> p;
    proto::put_str(p, std::string(300, 'x'));
    check(p.size() == 256 && p[0] == 255, "string truncation");
  }
  if (failures == 0)
    std::printf("protocol_host_test: all checks passed\n");
  return failures == 0 ? 0 : 1;
}
