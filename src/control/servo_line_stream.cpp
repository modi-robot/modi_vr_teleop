#include "control/servo_line_stream.hpp"

#include <algorithm>
#include <cmath>
#include <stdexcept>

namespace modi_vr_teleop {
using namespace std::chrono_literals;
ServoLineStream::ServoLineStream(const int& delay_ms, const int& timeout_ms)
    : timeout_(timeout_ms), delay_(delay_ms) {
  if (delay_ms < 0 || delay_ms > 15 || delay_ms >= timeout_ms)
    throw std::invalid_argument("插值延时须在 0 到 15 ms 内且小于手柄超时");
}

bool ServoLineStream::Update(
    const CartesianTarget& target, const CartesianTarget& measured,
    const double& period, const std::chrono::steady_clock::time_point& expires,
    const ArmSelection& reanchor) {
  const auto stamp = expires - timeout_;
  if (target.empty() || target.size() != measured.size() ||
      !std::isfinite(period) || period <= 0. ||
      (!history_.empty() &&
       (stamp < history_.back().first || target.size() != output_.size()))) {
    Reset();
    return false;
  }
  for (std::size_t i = 0; i < target.size(); ++i) {
    if (!target[i].matrix().allFinite() || !measured[i].matrix().allFinite()) {
      Reset();
      return false;
    }
  }
  if (!history_.empty() && stamp - history_.back().first >= kInputBrakeDelay)
    Reset();
  if (history_.empty()) {
    output_ = measured;
    if (delay_ > 0ms) history_.emplace_back(stamp - delay_, measured);
  } else if (sampled_ > history_.back().first && stamp > sampled_) {
    // 已保持上一帧一段时间。把已输出的位姿作为新起点，避免追赶缺失的轨迹。
    history_.clear();
    history_.emplace_back(sampled_, output_);
  }
  if (!history_.empty() && history_.back().first == stamp)
    history_.back().second = target;
  else
    history_.emplace_back(stamp, target);
  while (history_.size() > 8) history_.pop_front();
  for (const auto i : reanchor) {
    if (i >= target.size()) {
      Reset();
      return false;
    }
    // 跟踪丢失时不得继续追赶旧目标，另一只手的插值节点保持不变。
    output_[i] = target[i];
    for (auto& node : history_) node.second[i] = target[i];
  }
  return true;
}

const CartesianTarget& ServoLineStream::Sample(
    const std::chrono::steady_clock::time_point& now) {
  if (history_.empty()) return output_;
  const auto age = now - history_.back().first;
  if (age < 0ms || age >= std::min(timeout_, kInputBrakeDelay)) {
    Reset();
    return output_;
  }
  sampled_ = now - delay_;
  while (history_.size() > 1 && history_[1].first <= sampled_)
    history_.pop_front();
  const auto& [start, from] = history_.front();
  if (history_.size() == 1 || sampled_ <= start) {
    output_ = from;
    return output_;
  }
  const auto& [end, to] = history_[1];
  const double fraction =
      std::chrono::duration<double>(sampled_ - start).count() /
      std::chrono::duration<double>(end - start).count();
  for (std::size_t i = 0; i < output_.size(); ++i) {
    output_[i].translation() =
        from[i].translation() +
        fraction * (to[i].translation() - from[i].translation());
    const Eigen::Quaterniond q0(from[i].linear()), q1(to[i].linear());
    output_[i].linear() =
        q0.slerp(fraction, q1).normalized().toRotationMatrix();
  }
  return output_;
}

void ServoLineStream::Reset() {
  history_.clear();
  output_.clear();
  sampled_ = {};
}
}  // namespace modi_vr_teleop
