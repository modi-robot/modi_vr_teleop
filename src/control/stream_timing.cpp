#include "control/stream_timing.hpp"

#include <algorithm>
#include <cmath>

namespace modi_vr_teleop {
using namespace std::chrono_literals;
void StreamTiming::Observe(const std::chrono::steady_clock::time_point& stamp) {
  using Milliseconds = std::chrono::duration<double, std::milli>;
  const auto capacity = stamps_.size();
  if (size_) {
    const auto last = stamps_[(first_ + size_ - 1) % capacity];
    if (stamp <= last) return;
    if (stamp - last >= 100ms) {
      size_ = 0;
      squares_ = 0.;
    } else {
      while (size_ > 1 && (size_ == capacity || stamp - stamps_[first_] > 1s)) {
        const auto next = (first_ + 1) % capacity;
        const double old =
            Milliseconds(stamps_[next] - stamps_[first_]).count();
        squares_ -= old * old;
        first_ = next;
        --size_;
      }
      const double dt = Milliseconds(stamp - last).count();
      squares_ += dt * dt;
    }
  }
  stamps_[(first_ + size_) % capacity] = stamp;
  ++size_;
}

void StreamTiming::Read(const std::chrono::steady_clock::time_point& now,
                        double& hz, double& jitter_ms) const {
  hz = 0.;
  jitter_ms = 0.;
  if (size_ < 2) return;
  const auto last = stamps_[(first_ + size_ - 1) % stamps_.size()];
  if (now - last >= 100ms) return;
  const double count = static_cast<double>(size_ - 1);
  const double mean =
      std::chrono::duration<double, std::milli>(last - stamps_[first_])
          .count() /
      count;
  hz = 1000. / mean;
  jitter_ms = std::sqrt(std::max(0., squares_ / count - mean * mean));
}
}  // namespace modi_vr_teleop
