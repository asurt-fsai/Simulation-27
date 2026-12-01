#pragma once

#include <chrono>
#include <optional>

namespace carla_telemetry {

// The VCU sends one bit until the AI echoes it, then alternates the bit.
// Callers serialize access and supply monotonic time.
class VcuHandshake {
 public:
  using Clock = std::chrono::steady_clock;
  static constexpr auto kReplyWindow = std::chrono::milliseconds(50);
  static constexpr auto kCycle = std::chrono::milliseconds(10);

  enum class State { Waiting, Ready, CommsLost };

  void restart_cycle() {
    // Only reconstructing the simulated VCU can clear a latched fault.
    if (state_ == State::CommsLost) return;
    state_ = State::Waiting;
    reply_due_.reset();
  }

  State state(Clock::time_point now) {
    if (reply_due_ && now >= *reply_due_) {
      state_ = State::CommsLost;
      reply_due_.reset();
    }
    return state_;
  }

  std::optional<bool> challenge(Clock::time_point now) {
    if (state(now) == State::CommsLost) return std::nullopt;
    if (!reply_due_) {
      bit_ = !bit_;
      reply_due_ = now + kReplyWindow;
    }
    return bit_;
  }

  void reply(bool bit, Clock::time_point now) {
    if (state(now) == State::CommsLost || !reply_due_ || bit != bit_) return;
    state_ = State::Ready;
    reply_due_.reset();
  }

 private:
  State state_ = State::Waiting;
  bool bit_ = false;
  std::optional<Clock::time_point> reply_due_;
};

}  // namespace carla_telemetry
