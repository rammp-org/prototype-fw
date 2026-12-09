#pragma once

// CalibrationRunner: the one-click EYOU stand zeroing.
//
// The stand: the motor is bolted in its mount on the base plate, a light arm
// with a rounded tip is bolted to the output (16x M4 on PCD 77). With the tip
// touching the plate, an output M4 hole is at 12 o'clock: that pose is the
// motor's zero.
//
// The procedure (all under a low torque limit, so a crash is harmless):
//   start   the arm raised a few degrees above the plate (jog it there), drive enabled
//   run i   from the start, move toward the plate at `approach_dps`; over the
//           first `lead_in_deg` learn the free-running torque (mean + noise),
//           then watch for the torque to rise above it by
//           max(threshold, sigma_k * noise) for 3 samples in a row = contact.
//           The contact angle is where that rise began (the last sample still
//           within a quarter of the threshold), not where the drive stopped.
//           Halt, return to the start.
//   check   the runs must agree within `spread_tol_deg`, else NO zero is set
//   zero    the mean contact angle becomes 0 (zero_at), saved to NVS if asked
// The torque limit and profile in force before the start are restored on every
// exit path (done, failed, aborted).
//
// Torque here is the drive's 0x6077 (per-thousand of rated). On a non -F PHU
// it is computed from motor current, so it carries the gear friction: the
// baseline subtraction is what removes it, which is why every run approaches
// from the same side at the same speed.

#include <algorithm>
#include <atomic>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <functional>
#include <limits>
#include <memory>
#include <mutex>
#include <numeric>
#include <string>
#include <vector>

#include "calibration_protocol.hpp"
#include "eyou_motor.hpp"
#include "logger.hpp"
#include "task.hpp"

class CalibrationRunner {
public:
  using Config = cal_protocol::Config;
  using Status = cal_protocol::Status;
  using State = cal_protocol::State;
  using Phase = cal_protocol::Phase;

  CalibrationRunner(EyouMotor &motor, uint16_t max_torque_permille)
      : motor_(motor)
      , max_torque_permille_(max_torque_permille)
      , logger_({.tag = "Calibration", .level = espp::Logger::Verbosity::INFO}) {}

  /// Start a run. Returns an empty string when started, else why not.
  std::string start(const Config &requested) {
    if (busy())
      return "a calibration is already running";
    Config c = requested;
    if (c.direction != 1 && c.direction != -1)
      return "direction must be +1 or -1";
    if (c.runs < 1 || c.runs > cal_protocol::kMaxRuns)
      return "runs must be 1.." + std::to_string(cal_protocol::kMaxRuns);
    if (c.torque_limit_permille == 0 || c.torque_limit_permille > max_torque_permille_)
      return "torque limit must be 1.." + std::to_string(max_torque_permille_) +
             " permille (the device maximum)";
    if (!(c.approach_dps > 0.05f && c.approach_dps <= 20.0f))
      return "approach speed must be 0.05..20 deg/s";
    if (!(c.return_dps > 0.5f && c.return_dps <= 60.0f))
      return "return speed must be 0.5..60 deg/s";
    if (!(c.lead_in_deg >= 0.5f && c.max_travel_deg > c.lead_in_deg + 1.0f &&
          c.max_travel_deg <= 90.0f))
      return "need lead-in >= 0.5 deg and max travel (<= 90) > lead-in + 1 deg";
    if (!(c.sigma_k > 0.0f) || !(c.spread_tol_deg > 0.0f))
      return "sigma_k and the spread tolerance must be positive";
    abort_ = false;
    {
      std::lock_guard<std::mutex> lock(mutex_);
      status_ = Status{};
      status_.state = State::Running;
      status_.runs = c.runs;
      status_.node_id = motor_.node_id();
      status_.contact_deg.fill(std::numeric_limits<float>::quiet_NaN());
      status_.message = "starting";
      ++version_;
    }
    if (task_)
      task_->stop(); // the previous (finished) run's task
    task_ = std::make_unique<espp::Task>(espp::Task::Config{
        .callback = [this, c](std::mutex &, std::condition_variable &) -> bool {
          run(c);
          return true; // one shot
        },
        .task_config = {.name = "eyou_cal", .stack_size_bytes = 8 * 1024},
        .log_level = espp::Logger::Verbosity::WARN});
    task_->start();
    return {};
  }

  void abort() { abort_ = true; }
  bool busy() const {
    std::lock_guard<std::mutex> lock(mutex_);
    return status_.state == State::Running;
  }
  Status status() const {
    std::lock_guard<std::mutex> lock(mutex_);
    return status_;
  }
  /// Bumped on every status change (the services send a status when it moves).
  uint32_t version() const { return version_.load(); }

private:
  struct Sample {
    float angle;
    float torque;
  };

  void update(const std::function<void(Status &)> &fn) {
    std::lock_guard<std::mutex> lock(mutex_);
    fn(status_);
    ++version_;
  }
  void phase(Phase p, const std::string &message) {
    logger_.info("{}", message);
    update([&](Status &s) {
      s.phase = p;
      s.message = message;
    });
  }
  bool finish(State state, const std::string &message) {
    if (state == State::Done)
      logger_.info("{}", message);
    else
      logger_.error("{}", message);
    update([&](Status &s) {
      s.state = state;
      s.phase = Phase::None;
      s.message = message;
    });
    return state == State::Done;
  }

  // statusword: Operation enabled, not faulted
  bool drive_enabled(bool &faulted) {
    uint16_t sw = 0;
    if (!motor_.get_statusword(sw, 100)) {
      faulted = true;
      return false;
    }
    faulted = (sw & 0x0008) != 0;
    return (sw & 0x006F) == 0x0027;
  }

  // wait for the move to finish (target reached, bit 10) or fail on fault / abort / timeout
  bool wait_reached(float timeout_s, std::string &why) {
    const auto t0 = std::chrono::steady_clock::now();
    vTaskDelay(pdMS_TO_TICKS(60)); // let the drive drop bit 10 for the new set-point
    while (true) {
      if (abort_) {
        why = "aborted";
        return false;
      }
      uint16_t sw = 0;
      if (motor_.get_statusword(sw, 100)) {
        if (sw & 0x0008) {
          why = "the drive faulted";
          return false;
        }
        if (sw & 0x0400)
          return true;
      }
      if (std::chrono::steady_clock::now() - t0 > std::chrono::duration<float>(timeout_s)) {
        why = "timed out waiting for the move to finish";
        return false;
      }
      vTaskDelay(pdMS_TO_TICKS(20));
    }
  }

  bool set_speed(float dps) {
    const float acc = std::max(5.0f, 4.0f * dps);
    return motor_.set_profile_position_config({.velocity_degrees_per_second = dps,
                                               .acceleration_degrees_per_second_squared = acc,
                                               .deceleration_degrees_per_second_squared =
                                                   std::max(20.0f, 10.0f * dps)});
  }

  bool run(const Config &c) {
    // --- preconditions + what to restore ---
    bool faulted = false;
    if (!drive_enabled(faulted))
      return finish(State::Failed, faulted ? "the drive is faulted or not answering: reset it, "
                                             "then Enable"
                                           : "enable the drive first");
    uint16_t old_limit = 0;
    EyouMotor::ProfilePositionConfig old_profile{};
    if (!motor_.get_max_torque(old_limit) || !motor_.get_profile_position_config(old_profile))
      return finish(State::Failed, "could not read the torque limit / profile from the drive");
    // never restore more than the device ceiling (a garbled read must not raise the limit)
    if (old_limit == 0 || old_limit > max_torque_permille_)
      old_limit = std::min<uint16_t>(c.torque_limit_permille, max_torque_permille_);
    auto restore = [&]() {
      motor_.set_profile_position_config(old_profile);
      motor_.set_max_torque(old_limit);
    };
    if (!motor_.set_max_torque(c.torque_limit_permille)) {
      restore();
      return finish(State::Failed, "could not set the calibration torque limit");
    }
    float start = 0.0f;
    if (!motor_.get_position(start)) {
      restore();
      return finish(State::Failed, "could not read the start position");
    }
    update([&](Status &s) { s.start_deg = start; });
    logger_.info("Calibrating node {}: start {:.3f} deg, direction {:+d}, {} runs, limit {} "
                 "permille",
                 motor_.node_id(), start, (int)c.direction, (int)c.runs, c.torque_limit_permille);

    std::vector<float> contacts;
    std::string why;
    for (uint8_t r = 1; r <= c.runs; ++r) {
      update([&](Status &s) { s.run = r; });
      // back to the start (the first run starts there)
      if (r > 1) {
        phase(Phase::ToStart, "run " + std::to_string(r) + ": back to the start");
        if (!set_speed(c.return_dps) || !motor_.move_absolute(start) ||
            !wait_reached(std::abs(c.max_travel_deg) / c.return_dps + 5.0f, why)) {
          motor_.halt();
          restore();
          return finish(abort_ ? State::Aborted : State::Failed,
                        "run " + std::to_string(r) + ": returning to the start: " +
                            (why.empty() ? "move refused" : why));
        }
      }
      float contact = 0.0f;
      if (!approach(c, r, start, contact, why)) {
        motor_.halt();
        // try to leave the arm raised even after a failure
        set_speed(c.return_dps);
        motor_.move_absolute(start);
        std::string ignored;
        wait_reached(std::abs(c.max_travel_deg) / c.return_dps + 5.0f, ignored);
        restore();
        return finish(abort_ ? State::Aborted : State::Failed,
                      "run " + std::to_string(r) + ": " + why);
      }
      contacts.push_back(contact);
      update([&](Status &s) { s.contact_deg[r - 1] = contact; });
      logger_.info("run {}: contact at {:.4f} deg", (int)r, contact);
    }

    // back to the start, then judge the runs
    phase(Phase::ToStart, "back to the start");
    set_speed(c.return_dps);
    if (!motor_.move_absolute(start) ||
        !wait_reached(std::abs(c.max_travel_deg) / c.return_dps + 5.0f, why)) {
      motor_.halt();
      restore();
      return finish(abort_ ? State::Aborted : State::Failed, "returning to the start: " + why);
    }
    const auto [lo, hi] = std::minmax_element(contacts.begin(), contacts.end());
    const float spread = *hi - *lo;
    const float mean = std::accumulate(contacts.begin(), contacts.end(), 0.0f) / contacts.size();
    update([&](Status &s) {
      s.mean_deg = mean;
      s.spread_deg = spread;
    });
    if (spread > c.spread_tol_deg) {
      restore();
      char buf[160];
      snprintf(buf, sizeof(buf),
               "runs disagree: spread %.3f deg > %.3f deg allowed. No zero set. Check the arm "
               "bolts / tip, then run again.",
               spread, c.spread_tol_deg);
      return finish(State::Failed, buf);
    }

    // the mean contact angle becomes 0: the arm sits at `start` now, so the
    // current position must read start - mean
    phase(Phase::Zeroing, "setting the zero");
    float now = 0.0f;
    if (!motor_.get_position(now) || !motor_.zero_at(now - mean)) {
      restore();
      return finish(State::Failed, "could not set the zero");
    }
    bool saved = false;
    if (c.save)
      saved = motor_.save_zero();
    const int32_t offset = motor_.zero_offset_pulses().value_or(0);
    update([&](Status &s) {
      s.zero_applied = true;
      s.zero_saved = saved;
      s.zero_offset_pulses = offset;
    });
    restore();
    char buf[200];
    snprintf(buf, sizeof(buf),
             "zero set%s: %d runs agree within %.3f deg; the arm now reads %.2f deg; offset %ld "
             "pulses",
             c.save ? (saved ? " and saved" : " (SAVE FAILED)") : " (not saved)", (int)c.runs,
             spread, now - mean, (long)offset);
    return finish(c.save && !saved ? State::Failed : State::Done, buf);
  }

  // one approach; `contact` is in the current angle frame
  bool approach(const Config &c, uint8_t r, float start, float &contact, std::string &why) {
    phase(Phase::Baseline, "run " + std::to_string(r) + ": approaching (learning the baseline)");
    if (!set_speed(c.approach_dps) || !motor_.move_incremental(c.direction * c.max_travel_deg)) {
      why = "the approach move was refused";
      return false;
    }
    std::vector<Sample> samples;
    samples.reserve(4096);
    double sum = 0.0, sum2 = 0.0;
    size_t nbase = 0;
    bool have_baseline = false;
    float mean = 0.0f, noise = 0.0f, threshold = 0.0f;
    int above = 0;
    const auto t0 = std::chrono::steady_clock::now();
    const float timeout_s = c.max_travel_deg / c.approach_dps * 1.5f + 5.0f;
    float furthest = 0.0f; // furthest travel seen (stall detection)
    auto last_progress = t0;
    while (true) {
      if (abort_) {
        why = "aborted";
        return false;
      }
      float angle = 0.0f;
      int16_t torque = 0;
      if (!motor_.get_position(angle, 50) || !motor_.get_torque(torque, 50)) {
        vTaskDelay(pdMS_TO_TICKS(2));
        continue;
      }
      const auto now = std::chrono::steady_clock::now();
      if (now - t0 > std::chrono::duration<float>(timeout_s)) {
        why = "timed out without contact";
        return false;
      }
      const float travel = c.direction * (angle - start);
      if (travel > furthest + 0.05f) {
        furthest = travel;
        last_progress = now;
      }
      samples.push_back({angle, static_cast<float>(torque)});
      if (travel >= c.max_travel_deg - 0.2f) {
        why = "no contact within " + std::to_string(c.max_travel_deg) +
              " deg (wrong direction? tip too high?)";
        return false;
      }
      if (!have_baseline) {
        // stalled inside the lead-in: the tip met the plate before the
        // baseline was learned (the start was too close)
        if (now - last_progress > std::chrono::seconds(2)) {
          char buf[200];
          snprintf(buf, sizeof(buf),
                   "the arm stopped after %.2f deg, inside the %.1f deg lead-in: the tip was "
                   "already that close to the plate. Start it higher (lead-in + 5 deg or more)",
                   furthest, c.lead_in_deg);
          why = buf;
          return false;
        }
        // learn the free-running torque over the second half of the lead-in
        // (the first half is the acceleration)
        if (travel >= 0.5f * c.lead_in_deg) {
          sum += torque;
          sum2 += static_cast<double>(torque) * torque;
          ++nbase;
        }
        if (travel >= c.lead_in_deg) {
          if (nbase < 15) {
            why = "only " + std::to_string(nbase) +
                  " baseline samples: slow the approach or lengthen the lead-in";
            return false;
          }
          mean = static_cast<float>(sum / nbase);
          noise = static_cast<float>(std::sqrt(std::max(0.0, sum2 / nbase - (sum / nbase) * (sum / nbase))));
          threshold = std::max(static_cast<float>(c.threshold_permille), c.sigma_k * noise);
          have_baseline = true;
          update([&](Status &s) {
            s.baseline_permille = mean;
            s.noise_permille = noise;
            s.threshold_permille = threshold;
          });
          phase(Phase::Approach, "run " + std::to_string(r) + ": watching for contact");
        }
      } else {
        const float rise = c.direction * (static_cast<float>(torque) - mean);
        above = rise > threshold ? above + 1 : 0;
        if (above >= 3) {
          phase(Phase::Halting, "run " + std::to_string(r) + ": contact, stopping");
          motor_.halt();
          // onset: walk back from the first of the 3 samples to the last one
          // still within a quarter of the threshold of the baseline
          size_t i = samples.size() - 3;
          while (i > 0) {
            const float d = c.direction * (samples[i - 1].torque - mean);
            if (d <= 0.25f * threshold)
              break;
            --i;
          }
          const size_t onset = i > 0 ? i - 1 : 0;
          contact = samples[onset].angle;
          const float contact_travel = c.direction * (contact - start);
          if (contact_travel < c.lead_in_deg + 0.25f) {
            why = "contact came right after the lead-in: start with the tip higher above the "
                  "plate";
            return false;
          }
          return true;
        }
        if (now - last_progress > std::chrono::seconds(3)) {
          why = "the arm stopped moving before the torque rose enough (threshold too high, or "
                "the torque limit is below the friction)";
          return false;
        }
      }
      vTaskDelay(1);
    }
  }

  EyouMotor &motor_;
  uint16_t max_torque_permille_;
  espp::Logger logger_;
  mutable std::mutex mutex_;
  Status status_{};
  std::atomic<uint32_t> version_{0};
  std::atomic<bool> abort_{false};
  std::unique_ptr<espp::Task> task_;
};
