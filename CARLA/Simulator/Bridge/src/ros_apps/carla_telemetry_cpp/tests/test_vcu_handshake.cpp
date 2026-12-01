#include "carla_telemetry/vcu_handshake.hpp"

#include <cstdlib>
#include <iostream>
#include <optional>

using carla_telemetry::VcuHandshake;
using namespace std::chrono_literals;

void check(bool condition, const char* description) {
  if (!condition) {
    std::cerr << description << '\n';
    std::exit(EXIT_FAILURE);
  }
}

int main() {
  using State = VcuHandshake::State;
  const VcuHandshake::Clock::time_point start{};
  VcuHandshake monitor;

  check(monitor.state(start) == State::Waiting, "Wait for the first correct echo");
  check(monitor.challenge(start) == true, "Send an initial challenge");
  monitor.reply(false, start + 9ms);
  check(monitor.challenge(start + 10ms) == true, "Repeat a challenge after a wrong echo");
  check(monitor.state(start + 48ms) == State::Waiting, "Wrong echoes cannot arm the VCU");
  monitor.reply(true, start + 49ms);
  check(monitor.state(start + 49ms) == State::Ready, "Accept the correct echo at 49 ms");

  monitor.reply(true, start + 49ms);
  check(monitor.challenge(start + 50ms) == false, "Alternate the challenge after a good echo");
  monitor.reply(true, start + 60ms);
  check(monitor.challenge(start + 90ms) == false, "Keep the same outstanding challenge");
  check(monitor.state(start + 99ms) == State::Ready, "Stay ready at 49 ms");
  monitor.reply(false, start + 100ms);
  check(monitor.state(start + 100ms) == State::CommsLost, "Latch a fault at 50 ms");

  monitor.restart_cycle();
  monitor.reply(false, start + 120ms);
  check(monitor.state(start + 120ms) == State::CommsLost, "Keep the fault after reactivation");
  check(!monitor.challenge(start + 120ms), "Stop sending challenges in the fault state");

  VcuHandshake silent;
  silent.challenge(start);
  check(silent.state(start + 50ms) == State::CommsLost, "Fault if the AI never answers");
}
