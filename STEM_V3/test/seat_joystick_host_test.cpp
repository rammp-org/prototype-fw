// Host test for seat_joystick.hpp (no ESP-IDF): the seat stick's rate jog against a
// fake controller (target, running move, STOP counter, a rectangular operable box).
#include "seat_joystick.hpp"

#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <string>
#include <vector>

namespace {
int failures = 0;
void check(bool ok, const char *what) {
  if (!ok) {
    std::printf("FAIL: %s\n", what);
    ++failures;
  }
}
bool near(float a, float b, float tol = 0.05f) { return std::fabs(a - b) <= tol; }

using Jog = stem::SeatJoystick;

struct FakeController {
  bool brakes{false};
  bool measuring{false};
  bool running{false};
  bool target_valid{true};
  float tx{0.0f}, ty{0.0f};
  float px{0.0f}, py{0.0f}; // measured pose
  uint32_t stops{0};
  float max_x{1000.0f}, max_y{1000.0f}; // operable box (x, y <= max)
  int moves{0};
  std::vector<std::string> warnings;

  Jog::MoveResult move(float x, float y) {
    if (brakes || measuring) {
      return Jog::MoveResult::Blocked;
    }
    if (x > max_x || y > max_y) {
      return Jog::MoveResult::Refused;
    }
    ++moves;
    tx = x;
    ty = y;
    target_valid = true;
    running = true;
    return Jog::MoveResult::Ok;
  }
  /// another source (console / CLI) moves the seat
  void console_move(float x, float y) {
    tx = x;
    ty = y;
    target_valid = true;
    running = true;
  }
  void stop() {
    ++stops;
    running = false;
  }

  Jog::Hooks hooks() {
    return {
        .blocked = [this]() -> const char * {
          return brakes ? "brakes" : measuring ? "measuring" : nullptr;
        },
        .moving = [this]() { return running; },
        .target = [this]() -> std::optional<Jog::Xy> {
          if (!target_valid) {
            return std::nullopt;
          }
          return Jog::Xy{tx, ty};
        },
        .pose = [this]() -> std::optional<Jog::Xy> { return Jog::Xy{px, py}; },
        .stop_count = [this]() { return stops; },
        .move = [this](float x, float y) { return move(x, y); },
        .warn = [this](const char *why) { warnings.emplace_back(why); },
    };
  }
};

/// one 100 ms tick with the stick at (x, y)
void tick(Jog &jog, uint32_t &t, float x, float y) {
  t += 100;
  jog.on_sample(x, y, t);
  jog.service(t);
}
} // namespace

int main() {
  // ---- deadband shaping -----------------------------------------------------
  check(stem::seat_jog_axis(0.2f) == 0.0f && stem::seat_jog_axis(-0.19f) == 0.0f,
        "inside the deadband is 0");
  check(near(stem::seat_jog_axis(1.0f), 1.0f) && near(stem::seat_jog_axis(-1.0f), -1.0f),
        "full stick is +-1");
  check(near(stem::seat_jog_axis(0.6f), 0.5f), "half way past the deadband is 0.5");
  check(near(stem::seat_jog_axis(3.0f), 1.0f) && stem::seat_jog_axis(NAN) == 0.0f,
        "clamped, NaN = 0");

  // ---- off at boot ------------------------------------------------------------
  {
    FakeController c;
    Jog jog(c.hooks());
    uint32_t t = 1000;
    tick(jog, t, 0.0f, 1.0f);
    check(jog.state() == Jog::State::Off && c.moves == 0, "off at boot: a full stick moves nothing");
  }

  // ---- jog up, release, settle ------------------------------------------------
  {
    FakeController c;
    c.tx = 10.0f;
    c.ty = 20.0f;
    Jog jog(c.hooks());
    jog.set_enabled(true);
    uint32_t t = 1000;
    tick(jog, t, 0.1f, 0.15f); // inside the deadband
    check(jog.state() == Jog::State::Idle && c.moves == 0, "deadband: no move");
    c.running = false;
    tick(jog, t, 0.0f, 1.0f); // full forward = up
    check(jog.state() == Jog::State::Jogging && c.moves == 1, "full stick starts a jog");
    check(near(jog.point().x, 10.0f) && near(jog.point().y, 20.0f + 1.5f),
          "first tick: one 0.1 s step (1.5 mm) from the controller target");
    check(near(c.ty, 21.5f + 15.0f * stem::kSeatJogLeadS), "the command leads the jog point");
    for (int i = 0; i < 9; ++i) {
      tick(jog, t, 0.0f, 1.0f);
    }
    check(near(jog.point().y, 35.0f, 0.1f), "1 s of full stick = 15 mm");
    check(near(jog.point().x, 10.0f), "x untouched by a pure y stick");
    const int before = c.moves;
    tick(jog, t, 0.0f, 0.0f); // released
    check(jog.state() == Jog::State::Idle && c.moves == before + 1 && near(c.ty, 35.0f, 0.1f),
          "release: one settle move to the jog point (lead dropped)");
    tick(jog, t, 0.0f, 0.0f);
    check(c.moves == before + 1, "centred: nothing more is sent");
    // stick right = forward (x)
    tick(jog, t, 1.0f, 0.0f); // re-press while the jog's own settle move still runs
    check(jog.state() == Jog::State::Jogging && near(jog.point().x, 11.5f),
          "a quick re-press continues from the jog's own settle move; stick right = seat forward");
  }

  // ---- dead man ----------------------------------------------------------------
  {
    FakeController c;
    Jog jog(c.hooks());
    jog.set_enabled(true);
    uint32_t t = 1000;
    c.running = false;
    tick(jog, t, 0.0f, 1.0f);
    tick(jog, t, 0.0f, 1.0f);
    const float y_at_last = jog.point().y;
    const int moves = c.moves;
    // samples stop: 200 ms later still fresh, then stale
    t += 200;
    jog.service(t);
    check(jog.state() == Jog::State::Jogging, "a 200 ms gap is still a held stick");
    t += 200;
    jog.service(t); // 400 ms since the last sample
    check(jog.state() == Jog::State::Idle, "dead man: no sample for > 300 ms = released");
    check(c.moves == moves + 2 && near(c.ty, jog.point().y), "dead man: settles on the jog point");
    check(jog.point().y > y_at_last, "(the 200 ms tick still stepped)");
  }

  // ---- gating: brakes / measuring, and enable off -------------------------------
  {
    FakeController c;
    c.brakes = true;
    Jog jog(c.hooks());
    jog.set_enabled(true);
    uint32_t t = 1000;
    tick(jog, t, 0.0f, 1.0f);
    check(jog.state() == Jog::State::Blocked && c.moves == 0, "brakes engaged: blocked, no move");
    c.brakes = false;
    tick(jog, t, 0.0f, 1.0f);
    check(jog.state() == Jog::State::Blocked && c.moves == 0,
          "brakes released with the stick held: still blocked until centred");
    tick(jog, t, 0.0f, 0.0f);
    c.running = false;
    tick(jog, t, 0.0f, 1.0f);
    check(jog.state() == Jog::State::Jogging, "centred, then a new push jogs");
    jog.set_enabled(false);
    const int moves = c.moves;
    tick(jog, t, 0.0f, 1.0f);
    check(jog.state() == Jog::State::Off && c.moves == moves + 1,
          "switched off mid-jog: one settle move, then nothing");
    tick(jog, t, 0.0f, 1.0f);
    check(c.moves == moves + 1, "off: the stick is ignored");
  }

  // ---- refused target: slide along the edge, else hold ---------------------------
  {
    FakeController c;
    c.max_y = 25.0f;
    c.ty = 20.0f;
    Jog jog(c.hooks());
    jog.set_enabled(true);
    uint32_t t = 1000;
    c.running = false;
    for (int i = 0; i < 10; ++i) {
      tick(jog, t, 1.0f, 1.0f); // up + forward into the y edge
    }
    check(jog.point().y <= 25.0f && c.ty <= 25.0f, "never commands past the edge");
    check(jog.point().x > 10.0f, "slides along the edge on the free axis (x)");
    const float x_slide = jog.point().x;
    for (int i = 0; i < 5; ++i) {
      tick(jog, t, 0.0f, 1.0f); // straight into the edge
    }
    check(jog.state() == Jog::State::Jogging && near(jog.point().x, x_slide),
          "pure push into the edge: holds");
    bool warned = false;
    for (const auto &w : c.warnings) {
      warned = warned || w.find("edge") != std::string::npos;
    }
    check(warned, "holding at the edge warns");
  }

  // ---- another source takes over: pause until centred -----------------------------
  {
    FakeController c;
    Jog jog(c.hooks());
    jog.set_enabled(true);
    uint32_t t = 1000;
    c.running = false;
    tick(jog, t, 0.0f, 1.0f);
    tick(jog, t, 0.0f, 1.0f);
    c.console_move(-50.0f, 0.0f); // console "Move to target" / CLI move
    const int moves = c.moves;
    tick(jog, t, 0.0f, 1.0f);
    check(jog.state() == Jog::State::Paused && c.moves == moves && near(c.tx, -50.0f),
          "console move mid-jog: paused, the console's target is kept");
    tick(jog, t, 0.0f, 1.0f);
    check(c.moves == moves, "paused while the stick stays deflected");
    tick(jog, t, 0.0f, 0.0f);
    check(jog.state() == Jog::State::Idle, "centred: idle again");
    tick(jog, t, 0.0f, 1.0f); // the console move is still running
    check(jog.state() == Jog::State::Paused && c.moves == moves,
          "a jog does not start while another move runs");
    tick(jog, t, 0.0f, 0.0f);
    c.running = false; // console move done
    tick(jog, t, 0.0f, 1.0f);
    check(jog.state() == Jog::State::Jogging && near(jog.point().x, -50.0f),
          "after it finishes, a new push jogs from the console's target");

    // STOP mid-jog
    c.stop();
    const int m2 = c.moves;
    tick(jog, t, 0.0f, 1.0f);
    check(jog.state() == Jog::State::Paused && c.moves == m2, "STOP mid-jog: paused, nothing sent");
    tick(jog, t, 0.0f, 0.0f);
    tick(jog, t, 0.0f, 1.0f);
    check(jog.state() == Jog::State::Jogging, "centred after STOP: jogs again");
  }

  // ---- no target: starts from the measured pose -------------------------------------
  {
    FakeController c;
    c.target_valid = false;
    c.running = false;
    c.px = 5.0f;
    c.py = -3.0f;
    Jog jog(c.hooks());
    jog.set_enabled(true);
    uint32_t t = 1000;
    tick(jog, t, 1.0f, 0.0f);
    check(jog.state() == Jog::State::Jogging && near(jog.point().x, 6.5f) &&
              near(jog.point().y, -3.0f),
          "no valid target: the jog starts from the measured pose");
  }

  if (failures == 0) {
    std::printf("seat joystick host test: all checks passed\n");
  }
  return failures == 0 ? EXIT_SUCCESS : EXIT_FAILURE;
}
