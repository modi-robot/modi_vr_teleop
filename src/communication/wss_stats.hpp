#pragma once

#include <chrono>
#include <cstdint>
#include <thread>

namespace modi_vr_teleop {
// Optional diagnostics for one WebSocket listener. Observe is called only
// by its network executor. No disk I/O, waits or retries on this thread.
class WssStats {
 public:
  WssStats() noexcept;
  ~WssStats();
  WssStats(const WssStats&) = delete;
  WssStats& operator=(const WssStats&) = delete;
  void Connected() noexcept {
    ++connection_;
    last_ = sampled_ = 0;
    client_ms_ = 0.;
  }
  void Observe(int socket, std::chrono::steady_clock::time_point received,
               double client_ms) noexcept;

 private:
  int sender_ = -1;
  unsigned connection_ = 0, dropped_ = 0;
  std::int64_t last_ = 0, sampled_ = 0;
  double client_ms_ = 0.;
  std::thread writer_;
};
}  // namespace modi_vr_teleop
