#pragma once
// The chair build's SeatRunner hooks (seat_runner.hpp): the joystick's seat moves done by
// stem::StemSeat (STEM_V3/main/stem_seat.hpp), the same seat the console moves.
//
// Frames: the wire (and the STEM console) measure the seat from its CAD home, M3 at (66, 208.5)
// in the analysis frame; StemController::move_to and State::pose_x / pose_y measure it from its
// IK reference (Config::reference). The swivel: seat degrees, + = left, both sides.
// Speeds: the controller's and the swivel's defaults (rpm / dps 0).
#include <cmath>
#include <functional>
#include <optional>
#include <string>

#include "operable_region.hpp"
#include "seat_runner.hpp"
#include "stem_seat.hpp"

namespace base {

inline SeatRunner::Hooks stem_seat_hooks(stem::StemSeat &seat, std::function<void()> stop_seat) {
  constexpr float kCadHomeX = 66.0f, kCadHomeY = 208.5f; // the console's x_rel / y_rel origin
  SeatRunner::Hooks h;
  h.start_point = [&seat](SeatRunner::Point p) -> std::string {
    auto &c = seat.controller();
    const auto &ref = c.config().reference;
    const auto r = c.move_to(p.x + kCadHomeX - ref.x, p.y + kCadHomeY - ref.y, 0.0f);
    return r == stem::StemController::Result::Ok ? std::string() : std::string(stem::StemController::to_string(r));
  };
  h.start_swivel = [&seat](float deg) -> std::string {
    const auto r = seat.swivel().move_to(deg, 0.0f);
    return r == stem::SeatSwivel::Result::Ok ? std::string() : std::string(stem::SeatSwivel::to_string(r));
  };
  h.zero_swivel = [&seat]() -> std::string {
    const auto r = seat.swivel().set_zero_here();
    return r == stem::SeatSwivel::Result::Ok ? std::string() : std::string(stem::SeatSwivel::to_string(r));
  };
  h.jog_swivel = [&seat](float deg) -> std::string {
    const auto r = seat.swivel().jog(deg, 0.0f);
    return r == stem::SeatSwivel::Result::Ok ? std::string() : std::string(stem::SeatSwivel::to_string(r));
  };
  h.stop = std::move(stop_seat);
  h.point_moving = [&seat] { return seat.controller().moving(); };
  h.swivel_moving = [&seat] { return seat.swivel().snapshot().moving; };
  // reads the six pair positions (CAN): SeatRunner calls it every 500 ms, not on every status
  h.pose = [&seat]() -> std::optional<SeatRunner::Point> {
    auto &c = seat.controller();
    const auto st = c.snapshot(false);
    if (!st.pose_valid)
      return std::nullopt;
    const auto &ref = c.config().reference;
    return SeatRunner::Point{st.pose_x + ref.x - kCadHomeX, st.pose_y + ref.y - kCadHomeY};
  };
  h.swivel = [&seat]() -> std::optional<float> {
    const float d = seat.swivel().snapshot().seat_deg;
    return std::isfinite(d) ? std::optional<float>(d) : std::nullopt;
  };
  // inside the route region (a route segment must stay inside it): the seat plans its own route
  h.point_ok = [](SeatRunner::Point p) {
    const float x = p.x + kCadHomeX, y = p.y + kCadHomeY;
    const auto &v = stem::region::kVisibility;
    bool in = false;
    for (size_t i = 0, j = v.size() - 1; i < v.size(); j = i++)
      if ((v[i].y > y) != (v[j].y > y) && x < (v[j].x - v[i].x) * (y - v[i].y) / (v[j].y - v[i].y) + v[i].x)
        in = !in;
    return in;
  };
  return h;
}

} // namespace base
