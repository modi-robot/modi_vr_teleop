#include "control/teleop_controller.hpp"

#include <algorithm>
#include <cerrno>
#include <cmath>
#include <set>
#include <stdexcept>
#include <thread>

namespace modi_vr_teleop {
using namespace std::chrono_literals;
TeleopController::TeleopController(RobotInterface& robot,
                                   const ControlConfig& config)
    : robot_(robot),
      config_(config),
      hands_(robot.GetDescription().arms.size()) {
  if (hands_.empty() || config.timeout_ms <= 0 ||
      !(config.frequency_hz > 0 && config.frequency_hz <= 200) ||
      !(config.precision_scale > 0 && config.precision_scale <= 1) ||
      !(std::isfinite(config.rotation_scale) && config.rotation_scale > 0 &&
        std::isfinite(config.position_scale) && config.position_scale > 0))
    throw std::invalid_argument("控制参数或机器人布局无效");
  for (const double value :
       {config.min_cutoff_hz, config.position_beta, config.rotation_beta,
        config.derivative_cutoff_hz}) {
    if (!std::isfinite(value) || value < 0. || value > 10000.)
      throw std::invalid_argument("手柄滤波参数无效");
  }
  if (config.derivative_cutoff_hz == 0.)
    throw std::invalid_argument("手柄速度截止频率须大于零");
  std::set<std::string> bound;
  for (const auto& arm : robot.GetDescription().arms) {
    if (arm.joint_indices.empty() ||
        (!arm.home.empty() && arm.home.size() != arm.joint_indices.size()) ||
        *std::max_element(arm.joint_indices.begin(), arm.joint_indices.end()) >=
            robot.GetDescription().joints.size() ||
        !bound.insert(arm.hand).second)
      throw std::invalid_argument("关节分组或手柄绑定无效");
    status_.engaged[arm.hand] = false;
    status_.tracking.try_emplace(arm.hand);
    status_.closure[arm.hand] = 0;
    status_.haptic_events[arm.hand] = 0;
  }
}

void TeleopController::Submit(const QuestFrame& frame) {
  std::lock_guard<std::mutex> lock(mutex_);
  const auto& model = robot_.GetDescription();
  const bool mismatch = frame.real_control != model.real_control ||
      (frame.real_control && (frame.selected_robot != model.model ||
                              frame.gripper_control != model.gripper_enabled));
  // 单侧松手时 StopMotion 会同步等待整机应答。只让另一侧已接管的
  // 夹爪继续响应新帧，不能在这里建立握持或从断流中自动恢复。
  if (held_gripper_) {
    const auto& arm = robot_.GetDescription().arms[*held_gripper_];
    const auto it = frame.hands.find(arm.hand);
    const auto lifetime = std::min(
        kInputBrakeDelay, std::chrono::milliseconds(config_.timeout_ms));
    if (mismatch || frames_.size() >= 32 || it == frame.hands.end() || !it->second.grip ||
        frame.released.count(arm.hand) || frame.stamp < stopping_input_ ||
        frame.stamp - stopping_input_ >= lifetime ||
        robot_.SetGripper(
            {arm.name, it->second.trigger, frame.stamp + lifetime})) {
      robot_.StopGripper(arm.name);
      held_gripper_.reset();
    } else {
      stopping_input_ = frame.stamp;
    }
  }
  // An old simulation browser or replay tool cannot arm a real session.
  // Treat mode mismatch like a disconnect, including while already moving.
  if (frames_.size() >= 32 || mismatch) {
    frames_.clear();
    // 队列溢出时强制断开离合，不允许跳过松手边沿。
    frames_.push_back(QuestFrame{});
  } else {
    frames_.push_back(frame);
  }
  if (robot_.GetDescription().relative_hand_pose) input_ready_.notify_one();
}

void TeleopController::WaitForControlCycle() {
  if (!robot_.GetDescription().relative_hand_pose) {
    robot_.WaitForControlCycle();
    return;
  }
  // 即使刚处理过输入，也允许后续帧唤醒已逾期的定时等待。虚拟机的
  // 定时器可能迟到几十毫秒，单纯 sleep_until 时收帧通知无法唤醒它。
  // 不能提前消费积压帧，也不能绕过本周期的发布间隔。
  std::unique_lock<std::mutex> lock(mutex_);
  input_ready_.wait_until(lock, heartbeat_, [this] {
    return !frames_.empty() &&
           (!consumed_input_ || std::chrono::steady_clock::now() >= heartbeat_);
  });
}

void TeleopController::Reset(bool notify_fault) {
  for (std::size_t i = 0; i < hands_.size(); ++i)
    if (hands_[i].gripper_active)
      robot_.StopGripper(robot_.GetDescription().arms[i].name);
  if (owns_motion_) {
    const auto code = robot_.StopMotion();
    if (code)
      status_.error = code;
    else
      owns_motion_ = false;
  }
  // 停止请求先行。只增加事件序号，头显回传由既有定时器异步处理。
  if (notify_fault) {
    for (const auto& [side, engaged] : status_.engaged)
      if (engaged) ++status_.haptic_events.at(side);
  }
  fresh_input_ = false;
  reanchor_.clear();
  status_.braking = false;
  status_.input_age_ms = -1.;
  status_.returning.clear();
  rejoin_ = {};
  home_feedback_ = {};
  status_.target_rejected = false;
  for (auto& item : status_.engaged) item.second = false;
  for (auto& item : status_.tracking) item.second.active = false;
  for (auto& hand : hands_) hand = Hand{};
  status_.frame = QuestFrame{};
  status_.ready = false;
}

// TCP 堵塞时，第一帧的到达间隔很长，后面可能数帧在一拍内到齐。
// 每次只消费按键、取消和定位边沿，直到积压消退并确认输入连续。
bool TeleopController::Rejoin::Observe(const QuestFrame& prev,
                                      const QuestFrame& frame, Time now,
                                      bool home) {
  using Ms = std::chrono::duration<double, std::milli>;
  const double xr = frame.client_time_ms - prev.client_time_ms;
  const double gap = Ms(frame.stamp - prev.stamp).count();
  if (!(prev.client_time_ms > 0. && xr > 0. && xr < 50.) || gap < 0.)
    return false;
  // 自动回位还需要看到输入持续采样的证据，不能恢复暂停了的 XR 会话。
  if ((home && gap >= 40. && xr > 30.) ||
      (verifying_grip && (xr < 5. || xr > 25.))) return false;
  ++samples;
  backlog_ms = std::max(0., backlog_ms + gap - xr);
  const bool current = gap >= 4. && gap < 32. && xr >= 5. && xr <= 30. &&
                       backlog_ms + Ms(now - frame.stamp).count() <= 18.;
  clean = current ? clean + 1 : 0;
  // 手动跟随只重设零增量基准。补帧已追平时，本批最后一帧就可对齐，
  // 不必再等待两个 72 Hz 周期。回位始终要求连续正常到达。
  if (!home && samples >= (verifying_grip ? 5u : 2u) &&
      backlog_ms + Ms(now - frame.stamp).count() <= 10.)
    clean = 2;
  if (verifying_grip && samples >= 5 && clean >= 2) caught_up = true;
  return true;
}

TeleopController::HomeFeedback::Result TeleopController::HomeFeedback::Observe(
    const RobotState& state, bool at_goal, std::chrono::steady_clock::time_point now) {
  // 仅比较反馈源内的时间间隔。启动和停稳超时始终用本机单调时钟。
  const auto stamp = state.feedback_stamp;
  if (stamp <= 0ns || stamp < last_stamp) return Result::stale;
  const bool fresh = stamp > last_stamp;
  last_stamp = stamp;
  if (idle_since == std::chrono::steady_clock::time_point{}) {
    if (fresh && state.busy) started = true;
    if (!started && !(fresh && at_goal)) {
      // 板端最多等待 100 ms 复核起步，另留传输与反馈时间。短轨迹也可凭连续到位反馈确认。
      return now - start > 180ms ? Result::no_start : Result::running;
    }
    if (state.busy) return Result::running;
    idle_since = now;
  }
  if (now - idle_since >= 1s) return Result::timeout;
  if (!fresh) return Result::settling;

  // ROS 驱动仅在空闲且全部实测关节速度低于 0.002 rad/s 时允许回位。
  if (!state.can_home || state.busy) {
    stable_samples = 0;
    return Result::settling;
  }
  if (!stable_samples || at_goal != stable_at_goal) {
    stable_since = stamp;
    stable_at_goal = at_goal;
    stable_samples = 0;
  }
  // 到位需持续停稳。未到位保留更长观察窗，避免误报末段反馈滞后。
  if (++stable_samples < 3 || stamp - stable_since < (at_goal ? 40ms : 200ms))
    return Result::settling;
  return at_goal ? Result::reached : Result::missed;
}

const TeleopStatus& TeleopController::Tick(
    const std::optional<std::chrono::steady_clock::time_point>& cycle_time) {
  std::deque<QuestFrame> batch;
  {
    std::lock_guard<std::mutex> lock(mutex_);
    batch.swap(frames_);
  }
  // 先取出这一批输入再读时钟。网络线程在取锁前入队的帧也可能晚于周期入口。
  const auto now = cycle_time ? *cycle_time : std::chrono::steady_clock::now();
  const auto& model = robot_.GetDescription();
  const bool real = model.real_control;
  if (model.relative_hand_pose) {
    consumed_input_ = !batch.empty();
    // 空闲时保持绝对节拍，长时间调度延迟后直接跳过错过的周期。
    if (consumed_input_ || heartbeat_ + 5ms <= now) heartbeat_ = now;
    heartbeat_ += 5ms;
  }
  for (const auto& frame : batch)
    if (!frame.hands.empty() && frame.stamp <= now &&
        frame.stamp.time_since_epoch().count())
      input_timing_.Observe(frame.stamp);
  input_timing_.Read(now, status_.input_hz, status_.input_jitter_ms);
  const auto timeout = std::chrono::milliseconds(config_.timeout_ms);
  auto& state = status_.robot;
  const bool had_feedback = !state.joints.empty();
  status_.interruption = nullptr;
  status_.home_event.clear();
  const auto at_home = [&](const ArmSelection& arms) {
    for (const auto i : arms) {
      const auto& arm = model.arms[i];
      for (std::size_t j = 0; j < arm.home.size(); ++j)
        if (std::abs(state.joints[arm.joint_indices[j]] - arm.home[j]) >= .005)
          return false;
    }
    return true;
  };
  const auto home_event = [&](const ArmSelection& arms, const char* reason) {
    if ((!real && !model.relative_hand_pose) || arms.empty()) return;
    status_.home_event = arms.size() == 2 ? "双臂" : model.arms[arms.front()].hand;
    status_.home_event += reason;
  };
  const auto lost_pose = [&](const ArmSelection& arms, const QuestFrame& frame) {
    home_event(arms, " 已取消，缺少有效定位");
    if (!real || arms.empty()) return;
    for (auto i : arms) {
      const auto& side = model.arms[i].hand;
      const auto it = frame.tracking_errors.find(side);
      if (it != frame.tracking_errors.end())
        status_.home_event += "，" + side + " " + it->second;
    }
  };
  // Report raw edges that cannot become a motion request. These bits never
  // enter the clutch, selection, timing or permission logic below.
  if (real) {
    for (const auto& f : batch) {
      const unsigned rising = f.raw_sticks & ~last_raw_sticks_;
      last_raw_sticks_ = f.raw_sticks;
      if (!rising) continue;
      if (!status_.returning.empty()) {
        // 即使另一侧定位不可靠，原始按键也可取消，绝不能用于启动。
        home_event(status_.returning, " 已取消，再次按下摇杆");
        Reset();
        return status_;
      }
      for (const auto& arm : model.arms) {
        const auto& side = arm.hand;
        if (!(rising & (side == "left" ? 1u : 2u))) continue;
        const auto it = f.tracking_errors.find(side);
        if (it != f.tracking_errors.end())
          status_.home_event = side + " 未启动，" + it->second;
        else if (!f.stick_home || !arm.input_enabled || arm.home.empty())
          status_.home_event = side + " 未启动，检查网页版本和选臂配置";
        else
          status_.home_event = side + " 未启动，需要先松开摇杆并确认定位和反馈有效";
      }
    }
  }
  const bool held = std::any_of(hands_.begin(), hands_.end(),
                                [](const Hand& h) { return h.engaged; });
  const bool was_busy = state.busy;
  const bool was_finished = state.finished;
  const auto error = robot_.ReadState(state);
  if (error || state.poses.size() != hands_.size() ||
      state.joints.size() != model.joints.size()) {
    status_.error = error ? error : -EINVAL;
    // ROS 驱动仅在新鲜反馈明确置位 fault 时返回 -EIO。
    const bool fault = model.relative_hand_pose && error == -EIO;
    if (held)
      status_.interruption = fault ? "控制器报告故障" : "反馈超时或数据无效";
    home_event(status_.returning, fault ? " 已取消，控制器报告故障或场景许可失效"
                                        : " 已取消，反馈或授权无效");
    if (!status_.home_event.empty())
      status_.home_event += "，反馈码=" + std::to_string(status_.error);
    state = RobotState{};
    Reset(fault);
    return status_;
  }
  if (!had_feedback && !owns_motion_) status_.error = 0;
  // 反馈中的故障与单次请求被拒绝不同。提示后仍走停止、重新握持流程。
  if (!state.ready && model.target_rejection_codes.count(state.error)) {
    for (std::size_t i = 0; i < hands_.size(); ++i)
      if (hands_[i].engaged && !hands_[i].next_haptic)
        ++status_.haptic_events.at(model.arms[i].hand);
    // 让回传的错误码反映当前规划器状态。
    if (status_.target_rejected) status_.error = 0;
  }
  if ((!state.ready && !state.can_home) ||
      (state.busy && !owns_motion_ && !status_.braking &&
       !home_feedback_.paused) ||
      (owns_motion_ &&
       (!state.ready || (!status_.ready && status_.returning.empty())))) {
    if (held)
      status_.interruption =
          state.busy && !owns_motion_ ? "其他运动占用" : "机器人或规划器未就绪";
    home_event(status_.returning, " 已取消，机器人未就绪");
    Reset();
    return status_;
  }
  if (!state.ready &&
      std::any_of(hands_.begin(), hands_.end(), [](const Hand& hand) {
        return hand.armed || hand.engaged;
      })) {
    if (held) status_.interruption = "机器人退出跟随状态";
    Reset();
  }
  // StopMotion 同步等待期间网络线程仍在收帧。用制动后收到的第一帧
  // 判定是否断流，后续仍逐帧校验时效，只用最新一帧重建基准。
  const auto next_input =
      status_.braking && !batch.empty() ? batch.front().stamp : now;
  // 50 ms 撤销运动后，只有已制动的裸臂、同一条带 XR 时钟的连接
  // 可以核对迟到的握持历史。没有新许可，不续发上一次位姿或夹爪命令。
  // 更短的自定义超时、回位、跟踪丢失、无时戳或任何断线都没有此窗口。
  const auto dry = next_input - status_.frame.stamp;
  const bool check_grip = held && status_.braking && !owns_motion_ &&
      model.relative_hand_pose && !model.gripper_enabled && timeout == 100ms &&
      rejoin_.active() && dry >= timeout && dry < 200ms &&
      !rejoin_.samples && state.ready && !state.busy &&
      state.feedback_stamp > rejoin_.stopped_after &&
      std::none_of(status_.tracking.begin(), status_.tracking.end(),
                   [](const auto& item) { return item.second.active; });
  if (check_grip) rejoin_.verifying_grip = true;
  if (rejoin_.verifying_grip && state.busy) {
    status_.interruption = "恢复期间出现其他运动，需松开重握";
    Reset();
    return status_;
  }
  if (status_.frame.stamp.time_since_epoch().count() &&
      dry >= timeout && !check_grip) {
    if (held) status_.interruption = "手柄输入超时";
    home_event(status_.returning, " 已取消，手柄输入超时");
    Reset();
    return status_;
  }
  if (status_.frame.stamp.time_since_epoch().count())
    status_.input_age_ms =
        std::chrono::duration<double, std::milli>(now - status_.frame.stamp)
            .count();
  // 最长只暂存离合意图，绝不延长目标的 50 ms 有效期。
  constexpr auto kOcclusionWindow = 700ms;
  // 单手缺帧按该侧上一次有效输入计时，不能用另一只手的采样续期。
  bool tracking_brake = false;
  for (std::size_t i = 0; i < hands_.size(); ++i) {
    auto& h = hands_[i];
    const auto& side = model.arms[i].hand;
    auto& loss = status_.tracking.at(side);
    if (!loss.active) continue;
    const auto recovered = std::find_if(
        batch.begin(), batch.end(), [&side](const QuestFrame& frame) {
          return frame.hands.count(side) || frame.released.count(side);
        });
    const auto age =
        (recovered == batch.end() ? now : recovered->stamp) - h.last_tracked;
    loss.duration_ms =
        std::chrono::duration_cast<std::chrono::milliseconds>(age).count();
    tracking_brake |= age >= kInputBrakeDelay || age >= timeout;
    const bool verified = h.grip_continuous && age < kOcclusionWindow &&
        now - h.last_tracked < kOcclusionWindow &&
        next_input - status_.frame.stamp < kInputBrakeDelay;
    if (age >= timeout && !verified) {
      loss.active = false;
      loss.timed_out = true;
      status_.engaged[side] = false;
      h = Hand{};
    }
  }
  // A lost hand is already excluded from the active mask on its first
  // invalid sample. Only a healthy, recently tracked peer may continue.
  if (tracking_brake && model.relative_hand_pose && model.independent_arms) {
    for (std::size_t i = 0; i < hands_.size(); ++i) {
      const auto& peer = hands_[i];
      if (peer.engaged && !status_.tracking.at(model.arms[i].hand).active &&
          now - peer.last_tracked < kInputBrakeDelay) {
        tracking_brake = false;
        break;
      }
    }
  }
  const auto silence = (batch.empty() ? now : batch.front().stamp) -
                       status_.frame.stamp;
  const bool timed_stream = model.relative_hand_pose && status_.frame.client_time_ms > 0.;
  // 迟到的 XR 历史须在制动后 250 ms 内追平，停稳等待始终受 1 s 限制。
  const bool catching_up = rejoin_.verifying_grip && !rejoin_.caught_up;
  if (rejoin_.active() && now - rejoin_.since >= (catching_up ? 250ms : 1s)) {
    if (held) status_.interruption = "未恢复连续输入或未停稳，需松开重握";
    home_event(status_.returning, " 已取消，等待连续输入或停稳超时");
    status_.error = -ETIMEDOUT;
    Reset();
    return status_;
  }
  // 控制线程停顿后也必须丢弃旧轨迹，等待新输入与停稳反馈。
  // 看到停跟边沿且有对应的到达空档时，丢弃卡在许可边缘的旧目标。
  const bool late_batch = timed_stream && !batch.empty() && silence >= 45ms &&
                          was_busy && !state.busy;
  // A downstream gap can expire the board lease even if every local XR
  // sample arrived on time. Never infer expiry from idle feedback alone.
  const bool expired_servo = timed_stream && owns_motion_ && !state.busy &&
                             state.servo_expired && status_.returning.empty();
  if (model.servo_topic && held && !status_.braking &&
      (tracking_brake || late_batch || expired_servo ||
       now - status_.frame.stamp >= kInputBrakeDelay)) {
    if (timed_stream && !tracking_brake)
      rejoin_ = Rejoin{now, state.feedback_stamp};
    status_.braking = true;
    for (std::size_t i = 0; i < hands_.size(); ++i) {
      if (hands_[i].gripper_active) {
        robot_.StopGripper(model.arms[i].name);
        hands_[i].gripper_active = false;
      }
    }
    if (owns_motion_) {
      status_.error = robot_.StopMotion();
      if (status_.error) {
        status_.interruption = "输入断流时制动失败";
        Reset();
        return status_;
      }
      owns_motion_ = false;
    }
    fresh_input_ = false;
    reanchor_.clear();
    for (auto& hand : hands_) {
      hand.target.reset();
      hand.hold.reset();
      hand.reference.reset();
      hand.stalled_since.reset();
      hand.blocked = false;
      hand.reach_pulse.reset();
    }
  }
  status_.ready = state.ready && status_.returning.empty();
  if (!status_.returning.empty()) {
    // The real controller permits up to 45 s, including feedback pacing.
    const auto elapsed = now - home_feedback_.requested;
    auto& fb = home_feedback_;
    const bool settling = fb.idle_since != Rejoin::Time{} ||
                          (fb.started && !state.busy);
    // 两个控制周期的余量。只在旧许可仍有效、已收到运行反馈时撤销，
    // 不以板端失效、未知停机或未启动为续动理由。
    if (real && timed_stream && !settling && !fb.paused && fb.started &&
        state.busy && owns_motion_ && silence >= 40ms &&
        (batch.empty() || batch.front().client_time_ms - status_.frame.client_time_ms <= 30.) &&
        now - status_.frame.stamp < kInputBrakeDelay && !at_home(status_.returning)) {
      status_.error = robot_.StopMotion();
      if (status_.error) {
        home_event(status_.returning, " 已取消，短暂停车失败");
        Reset();
        return status_;
      }
      owns_motion_ = false;
      if (++fb.pauses > 4) {
        home_event(status_.returning, " 已取消，通信连续不稳定");
        Reset();
        return status_;
      }
      fb.paused = true;
      rejoin_ = Rejoin{now, state.feedback_stamp};
      home_event(status_.returning, " 短暂停车，等待连续输入和关节停稳");
    }
    if (elapsed > (real ? 46s : 12s) ||
        (real && !settling && !fb.paused &&
         now - status_.frame.stamp >= kInputBrakeDelay)) {
      status_.error = -ETIMEDOUT;
      home_event(status_.returning, elapsed > (real ? 46s : 12s)
          ? " 已取消，回位超时" : " 已取消，手柄超过 50 ms 未更新");
      Reset();
      return status_;
    }
    // SDK 同步接口沿用原有的完成判定。
    if (!model.relative_hand_pose && !state.busy && elapsed > 100ms) {
      if (!at_home(status_.returning)) status_.error = -EIO;
      owns_motion_ = false;
      Reset();
      return status_;
    }
  }
  if (!model.relative_hand_pose && owns_motion_ && status_.ready && !state.busy &&
      (was_busy || (!was_finished && state.finished))) {
    // 仅在本会话的跟随完成边沿重新对齐，保留尚未提交的世界系平移和转角。
    for (std::size_t i = 0; i < hands_.size(); ++i) {
      auto& hand = hands_[i];
      if (!hand.engaged || !hand.target || !hand.reference) continue;
      const auto& measured = state.poses[i];
      const auto& sent = *hand.reference;
      // 目标在到位容差内时保留积累，避免连续的亚毫米输入被反复吞掉。
      if (!status_.target_rejected &&
          (sent.translation() - measured.translation()).norm() <= .0005 &&
          Eigen::AngleAxisd(sent.linear() * measured.linear().transpose())
                  .angle() <= .1 * std::acos(-1.) / 180.)
        continue;
      Eigen::Isometry3d next = measured;
      next.translation() += hand.target->translation() - sent.translation();
      next.linear() =
          hand.target->linear() * sent.linear().transpose() * measured.linear();
      hand.world.Align(next);
      hand.target = next;
      hand.reference = measured;
    }
  }
  // 同一批内若刚刚松手，请求停止前读取的反馈不能证明机器人已停稳。
  const bool braking_before_batch = status_.braking;
  ArmSelection home;
  for (const auto& frame : batch) {
    // 停止服务可能阻塞超过输入超时。仅丢弃持续握持期间积压的旧样本，
    // 逐帧检查真实到达间隔。断流、缺失、松手或末帧也过期时仍解除握持。
    const bool expired = now - frame.stamp >= timeout;
    const bool verify_gap = check_grip && &frame == &batch.front();
    const bool discard =
        expired && braking_before_batch && status_.braking &&
        &frame != &batch.back() &&
        std::all_of(status_.engaged.begin(), status_.engaged.end(),
                    [&frame](const auto& item) {
                      const auto it = frame.hands.find(item.first);
                      return !item.second ||
                             (it != frame.hands.end() && it->second.grip);
                    });
    if (frame.stamp.time_since_epoch().count() == 0 || frame.stamp > now ||
        (expired && !discard) || frame.hands.empty() ||
        (status_.frame.stamp.time_since_epoch().count() &&
         (frame.stamp < status_.frame.stamp ||
          ((braking_before_batch || home_feedback_.paused) &&
           frame.stamp - status_.frame.stamp >= (verify_gap ? 200ms : timeout))))) {
      if (held) {
        if (frame.hands.empty())
          status_.interruption = "连接中断或没有有效手柄";
        else if (frame.stamp > now)
          status_.interruption = "手柄帧时间晚于本次取帧";
        else if (expired && !discard)
          status_.interruption = "手柄帧在处理前已超时";
        else if (frame.stamp < status_.frame.stamp)
          status_.interruption = "手柄帧时间倒退";
        else
          status_.interruption = "手柄帧时间无效或制动时断流";
      }
      const auto& selection = home.empty() ? status_.returning : home;
      if (frame.hands.empty() && !frame.tracking_errors.empty())
        lost_pose(selection, frame);
      else
        home_event(selection, " 已取消，头显断流、跟踪丢失或输入时间无效");
      Reset();
      return status_;
    }
    // Only the current real UI advertises stick home. Require a fresh
    // press after an observed release. Client time can invalidate a frame,
    // but never extends the local receive-time lease.
    const auto& prev = status_.frame;
    // The headset clock only measures the interval between samples. Keep
    // the local receive clock for all expiry, home and tracking decisions.
    const bool timed = frame.client_time_ms > 0.;
    const bool was_timed = prev.client_time_ms > 0.;
    const double sample_ms = model.servo_topic && timed && was_timed
                                 ? frame.client_time_ms - prev.client_time_ms
                                 : 0.;
    const bool reset_clock =
        model.servo_topic &&
        (timed != was_timed ||
         (timed && !(sample_ms >= 5. && sample_ms < 50.)));
    const bool paused = home_feedback_.paused;
    if (rejoin_.verifying_grip) {
      // 必须逐帧证明所有参与者都保持原握持状态，没有按钮/模式变化。
      // 任一被积压的松手、追踪丢失、断流均使所有旧基准失效。
      for (std::size_t j = 0; j < hands_.size(); ++j) {
        const auto& side = model.arms[j].hand;
        const auto it = frame.hands.find(side);
        const auto prior = prev.hands.find(side);
        if (frame.raw_sticks || (it != frame.hands.end() && it->second.stick) ||
            (hands_[j].engaged &&
              (it == frame.hands.end() || prior == prev.hands.end() ||
               frame.released.count(side) || it->second.precision != hands_[j].precision ||
               !it->second.pose.matrix().allFinite() ||
               !it->second.pose.linear().isUnitary(1e-7) ||
               it->second.pose.linear().determinant() < 0. ||
               (it->second.pose.translation() -
                prior->second.pose.translation()).norm() > .15 ||
               Eigen::AngleAxisd(it->second.pose.linear() *
                                 prior->second.pose.linear().transpose()).angle() > .85)) ||
            ((it != frame.hands.end() && it->second.grip) != hands_[j].engaged)) {
          status_.interruption = "迟到帧中握持或跟踪已变化，需松开重握";
          Reset();
          return status_;
        }
      }
    }
    if (rejoin_.active() && !rejoin_.Observe(prev, frame, now, paused)) {
      if (held) status_.interruption = "恢复时手柄时间异常，需松开重握";
      home_event(status_.returning, " 已取消，恢复时手柄时间异常");
      Reset();
      return status_;
    }
    // 撤销运动后等待停稳时不再为回位续期，不能把延迟误报为轨迹取消。
    const bool confirming = !status_.returning.empty() &&
                            home_feedback_.started && !state.busy;
    const bool fresh_home = !real ||
        (frame.stick_home && prev.stick_home &&
         frame.stamp > prev.stamp &&
         (paused || confirming ||
          (now - frame.stamp < kInputBrakeDelay &&
           frame.stamp - prev.stamp < kInputBrakeDelay)) &&
         prev.client_time_ms > 0. && frame.client_time_ms > prev.client_time_ms &&
         frame.client_time_ms - prev.client_time_ms < kInputBrakeDelay.count());
    const bool real_grip = real && (frame.grip_pressed || std::any_of(
        frame.hands.begin(), frame.hands.end(),
        [](const auto& item) { return item.second.grip; }));
    if (real && (!status_.returning.empty() || !home.empty()) &&
        (!fresh_home || real_grip ||
         std::any_of(home.begin(), home.end(), [&](auto i) {
           return !frame.hands.count(model.arms[i].hand);
         }))) {
      const auto& selection = home.empty() ? status_.returning : home;
      if (real_grip) home_event(selection, " 已取消，检测到侧握键");
      else if (!fresh_home) home_event(selection, " 已取消，续期标记或手柄帧时间无效");
      else lost_pose(selection, frame);
      Reset();
      return status_;
    }
    const bool continuous_input = model.relative_hand_pose &&
        model.independent_arms && !model.gripper_enabled && timeout == 100ms &&
        !reset_clock && timed && was_timed && sample_ms <= 30. &&
        frame.stamp > prev.stamp && frame.stamp - prev.stamp < kInputBrakeDelay &&
        now - frame.stamp < kInputBrakeDelay && !frame.raw_sticks;
    status_.frame = frame;
    if (discard) continue;
    status_.input_age_ms =
        std::chrono::duration<double, std::milli>(now - frame.stamp).count();
    // Only the same continuous bare-arm grip may use the board's three
    // measured samples. Home, SDK, and ordinary starts retain their gates.
    const bool measured_stop = rejoin_.active() && timed_stream &&
        !model.gripper_enabled && state.stop_settled && status_.returning.empty();
    const bool resume =
        braking_before_batch && status_.braking && !state.busy &&
        (!rejoin_.active() || (rejoin_.clean >= 2 &&
                               (!rejoin_.verifying_grip || rejoin_.samples >= 5) &&
                               state.feedback_stamp > rejoin_.stopped_after)) &&
        &frame == &batch.back() &&
        std::all_of(status_.engaged.begin(), status_.engaged.end(),
                    [&frame](const auto& item) {
                      return !item.second || frame.hands.count(item.first) ||
                             frame.released.count(item.first);
                    }) &&
        now - frame.stamp < kInputBrakeDelay &&
        state.velocities.size() == model.joints.size() &&
        std::all_of(state.velocities.begin(), state.velocities.end(),
                    [measured_stop](double v) {
                      return std::abs(v) <= (measured_stop ? .10 : .01);
                    });
    bool checking_pose = false;
    bool gripping = false;
    bool released = false;
    ArmSelection clicked;
    for (std::size_t i = 0; i < hands_.size(); ++i) {
      if (!model.arms[i].input_enabled) continue;
      auto& h = hands_[i];
      const auto& side = model.arms[i].hand;
      const auto it = frame.hands.find(side);
      const auto* sample = it == frame.hands.end() ? nullptr : &it->second;
      if (sample) {
        gripping |= sample->grip;
        if (h.stick_up && sample->stick && !model.arms[i].home.empty())
          clicked.push_back(i);
      }
      h.stick_up = sample && !sample->stick;
      if (h.gripper_active && (!sample || !sample->grip)) {
        robot_.StopGripper(model.arms[i].name);
        h.gripper_active = false;
      }
      if (!status_.returning.empty()) {
        if ((sample && sample->grip) ||
            (!sample &&
             std::find(status_.returning.begin(), status_.returning.end(), i) !=
                 status_.returning.end())) {
          if (!sample) lost_pose(status_.returning, frame);
          else home_event(status_.returning, " 已取消，检测到侧握键");
          Reset();
          return status_;
        }
        continue;
      }
      if (!status_.ready) continue;
      auto& loss = status_.tracking.at(side);
      const bool explicit_release = frame.released.count(side) != 0;
      // Retain a bounded clutch only when THIS controller still reports
      // the original press on every frame. Never use an aggregate grip bit.
      const unsigned bit = side == "left" ? 1u : 2u;
      const bool same_press = continuous_input && !explicit_release &&
          (sample ? (sample->grip && !sample->stick && sample->precision == h.precision)
                  : ((frame.emulated_grips & bit) &&
                     bool(frame.emulated_precision & bit) == h.precision));
      if (loss.active && h.engaged && !explicit_release &&
          (!sample || sample->grip) && frame.stamp - h.last_tracked >= timeout) {
        if (!h.grip_continuous || !same_press ||
            frame.stamp - h.last_tracked >= kOcclusionWindow) {
          loss.active = false;
          loss.timed_out = true;
          status_.engaged[side] = false;
          h = Hand{};
          continue;
        }
        if (sample) {
          if (!h.reacquiring) {
            h.reacquiring = *sample;
            checking_pose = gripping = true;
            continue;
          }
          const auto& prior = h.reacquiring->pose;
          const auto& pose = sample->pose;
          if (!pose.matrix().allFinite() || !prior.matrix().allFinite() ||
              (pose.translation() - prior.translation()).norm() > .15 ||
              Eigen::AngleAxisd(pose.linear() * prior.linear().transpose()).angle() > .85) {
            loss.active = false;
            loss.timed_out = true;
            status_.engaged[side] = false;
            h = Hand{};
            continue;
          }
        }
      }
      if (!sample && !explicit_release && h.engaged && model.servo_topic) {
        h.grip_continuous = same_press && (!loss.active || h.grip_continuous);
        h.reacquiring.reset();
        gripping = true;
        if (!loss.active) {
          loss = TrackingLoss{};
          loss.active = true;
          // 只清掉缺失侧的超前量和插值点，在首个缺帧时固定实测位置。
          h.hold = state.poses[i];
          h.target.reset();
          h.reference.reset();
          h.stalled_since.reset();
          h.blocked = false;
          h.reach_pulse.reset();
          reanchor_.push_back(i);
          fresh_input_ = true;
        }
        ++loss.frames;
        const auto reason = frame.tracking_errors.find(side);
        loss.reason = reason == frame.tracking_errors.end() ? "该侧缺少有效输入"
                                                            : reason->second;
        loss.duration_ms =
            std::chrono::duration_cast<std::chrono::milliseconds>(
                now - h.last_tracked)
                .count();
        continue;
      }
      h.grip_continuous = false;
      h.reacquiring.reset();
      const bool recovered = loss.active;
      if (!sample || !sample->grip) {
        loss.active = false;
        if (!sample && h.engaged && !explicit_release)
          status_.interruption = "握持中的手柄跟踪丢失";
        released |= h.engaged;
        h.armed = sample != nullptr;
        h.stalled_since.reset();
        h.blocked = false;
        h.reach_pulse.reset();
        h.engaged = false;
        h.target.reset();
        status_.engaged[side] = false;
        continue;
      }
      if (!h.armed) continue;
      status_.closure[side] = sample->trigger;
      if (model.servo_topic && now - frame.stamp >= kInputBrakeDelay) continue;
      h.last_tracked = frame.stamp;
      loss.active = false;
      if (status_.braking && !resume) continue;
      if (!h.engaged || recovered || reset_clock ||
          sample->precision != h.precision ||
          status_.braking) {
        if (!sample->pose.matrix().allFinite()) {
          status_.interruption = "手柄位姿无效";
          Reset();
          return status_;
        }
        if (model.servo_topic) {
          h.filter.Reset(sample->pose, frame.stamp);
          if (model.independent_arms || (h.engaged && owns_motion_))
            reanchor_.push_back(i);
        }
        h.hold.reset();
        h.stalled_since.reset();
        h.blocked = false;
        h.reach_pulse.reset();
        h.mapper.Engage(*sample, frame.yaw, config_);
        if (!model.relative_hand_pose) h.world.Reset(state.poses[i]);
        h.engaged = true;
        h.precision = sample->precision;
        h.target.reset();
        if (model.servo_topic && (model.independent_arms || owns_motion_)) {
          // 重建精细控制基准时立刻覆盖发布流中的旧目标。
          h.target = model.relative_hand_pose ? Eigen::Isometry3d::Identity()
                                              : state.poses[i];
          fresh_input_ = true;
        }
        h.reference.reset();
        status_.engaged[side] = true;
      } else {
        fresh_input_ = true;
        const auto& measured = state.poses[i];
        Eigen::Vector3d previous_target =
            (h.target ? *h.target : measured).translation();
        // 无独立的工作空间边界反馈。连续 120 ms 都没有实测进展才
        // 清掉已受理的超前量，保留手柄上一个采样点以响应当前帧的反向增量。
        if (!model.relative_hand_pose && owns_motion_ && state.busy && h.reference &&
            h.target && !status_.target_rejected) {
          const Eigen::Vector3d lead =
              h.reference->translation() - measured.translation();
          const Eigen::AngleAxisd turn(h.reference->linear() *
                                       measured.linear().transpose());
          const bool waiting =
              lead.norm() > .0005 || turn.angle() > .1 * std::acos(-1.) / 180.;
          const bool progressed =
              h.stalled_since &&
              ((measured.translation() - h.progress_pose.translation()).norm() >
                   .0001 ||
               Eigen::AngleAxisd(measured.linear() *
                                 h.progress_pose.linear().transpose())
                       .angle() > .0005);
          if (progressed) h.blocked = false;
          if (!waiting && !h.blocked) h.stalled_since.reset();
          if (waiting && (!h.stalled_since || progressed)) {
            h.stalled_since = now;
            h.progress_pose = measured;
          }
          if (!h.blocked && waiting && h.stalled_since &&
              now - *h.stalled_since >= 120ms) {
            h.blocked_translation.setZero();
            h.blocked_rotation.setZero();
            if (lead.norm() > .0005) h.blocked_translation = lead.normalized();
            if (turn.angle() > .1 * std::acos(-1.) / 180.)
              h.blocked_rotation = turn.axis();
            // 话题平移受阻单独按方向计时，避免同一边界触发两次。
            if (!model.servo_topic ||
                (!h.reach_pulse && !h.blocked_rotation.isZero()))
              ++status_.haptic_events.at(side);
            h.blocked = true;
          }
          if (h.blocked) {
            // 多个手柄采样可能共用一个发送周期。只移除向外的积累，
            // 向内以及沿边界的增量保留到下一次下发。
            Eigen::Isometry3d corrected = *h.target;
            const auto& axis = h.blocked_translation;
            corrected.translation() -=
                axis * std::max(0., axis.dot(corrected.translation() -
                                             measured.translation()));
            const Eigen::AngleAxisd delta(corrected.linear() *
                                          measured.linear().transpose());
            const auto& rotation = h.blocked_rotation;
            Eigen::Vector3d angle = delta.angle() * delta.axis();
            angle -= rotation * std::max(0., rotation.dot(angle));
            corrected.linear() = measured.linear();
            if (angle.norm() > 1e-12)
              corrected.linear() =
                  Eigen::AngleAxisd(angle.norm(), angle.normalized()) *
                  measured.linear();
            h.world.Align(corrected);
            previous_target = corrected.translation();
          }
        }
        ControllerSample filtered = *sample;
        if (model.servo_topic &&
            !h.filter.Apply(filtered.pose, frame.stamp, config_,
                            sample_ms * .001)) {
          status_.interruption = "手柄位姿跳变或无效";
          Reset();
          return status_;
        }
        const auto relative = h.mapper.Advance(filtered);
        h.target = model.relative_hand_pose ? relative
                                            : h.world.Resolve(relative, measured);
        // 只有世界系末端目标可与实测末端直接相减，用来估计受阻。
        if (model.servo_topic && !model.relative_hand_pose) {
          // QP 可沿边界滑动或转腕。只判断末端沿请求方向的进展，
          // 不把丢弃越界积累、完成重对齐当成用户主动回拉。
          constexpr double kMinLead = .0015;     // 1.5 mm
          constexpr double kMinAdvance = .0005;  // 0.5 mm
          constexpr double kMinRetreat = .001;   // 1 mm
          const Eigen::Vector3d lead =
              h.target->translation() - measured.translation();
          if (h.reach_pulse) {
            const double advance =
                h.reach_direction.dot(measured.translation() - h.reach_origin);
            const double step = h.reach_direction.dot(h.target->translation() -
                                                      previous_target);
            h.retreat = std::max(0., h.retreat - step);
            if (advance >= kMinAdvance || h.retreat >= kMinRetreat)
              h.reach_pulse.reset();
          }
          if (!h.reach_pulse && lead.norm() > kMinLead) {
            h.reach_direction = lead.normalized();
            h.reach_origin = measured.translation();
            h.retreat = 0.;
            h.reach_pulse = now + 120ms;
          }
        }
      }
    }
    if (real && !clicked.empty() &&
        (!status_.returning.empty() || !home.empty())) {
      // A second click cancels the whole request, including two presses
      // observed in one batch. It must never start a different arm.
      home_event(home.empty() ? status_.returning : home, " 已取消，再次按下摇杆");
      Reset();
      return status_;
    }
    if (!status_.returning.empty()) continue;
    if (status_.braking && (!gripping || (resume && !checking_pose))) {
      status_.braking = false;
      rejoin_ = {};
    }
    if (released && model.independent_arms && !status_.braking &&
        std::any_of(hands_.begin(), hands_.end(),
                    [](const Hand& h) { return h.engaged; })) {
      // 同一帧更新两侧的授权，单侧松开不应重置另一侧的映射基准。
      fresh_input_ = true;
    } else if (released) {
      // SDK 停止作用于全部机械臂，保留另一只手柄的握持状态。
      if (owns_motion_) {
        if (model.servo_topic && model.gripper_enabled &&
            !status_.target_rejected && &frame == &batch.back()) {
          std::lock_guard<std::mutex> lock(mutex_);
          if (frames_.empty()) {
            for (std::size_t i = 0; i < hands_.size(); ++i) {
              const auto& h = hands_[i];
              if (h.engaged && h.gripper_active &&
                  h.last_tracked == frame.stamp) {
                held_gripper_ = i;
                stopping_input_ = frame.stamp;
              }
            }
          }
        }
        const auto code = robot_.StopMotion();
        {
          std::lock_guard<std::mutex> lock(mutex_);
          held_gripper_.reset();
        }
        if (code) {
          status_.error = code;
          Reset();
          return status_;
        }
        owns_motion_ = false;
        // 停止请求已受理，下一拍仍可能收到本会话的旧 busy 反馈。
        // 保留另一侧握持，待停稳后从实测位置重新建立映射。
        if (model.servo_topic &&
            std::any_of(hands_.begin(), hands_.end(),
                        [](const Hand& hand) { return hand.engaged; }))
          status_.braking = true;
      }
      last_command_ = now;
      fresh_input_ = false;
      reanchor_.clear();
      for (auto& h : hands_) {
        h.reference.reset();
        h.hold.reset();
        h.blocked = false;
        h.reach_pulse.reset();
        h.stalled_since.reset();
        h.next_haptic.reset();
      }
      if (status_.target_rejected) {
        status_.target_rejected = false;
        status_.error = 0;
      }
      home.clear();
    }
    if (!gripping && !real_grip && fresh_home && !released &&
        !owns_motion_ && !state.busy && state.can_home && !clicked.empty()) {
      home = clicked;
    } else if (real && !clicked.empty()) {
      if (gripping || real_grip || released || owns_motion_)
        home_event(clicked, " 未启动，请松开两侧握键并等停稳");
      else if (!fresh_home)
        home_event(clicked, " 未启动，手柄帧时间或网页回位标记无效");
      else
        home_event(clicked, " 未启动，关节未停稳或机器人忙");
    }
    if (gripping) home.clear();
  }
  if (!status_.returning.empty()) {
    // 先处理同批次的取消、丢帧和握键，再判定回位结果。
    if (home_feedback_.paused) {
      auto& fb = home_feedback_;
      // 旧的 busy 反馈可能还在路上。使用撤销之后连续的新反馈证明停稳，
      // 在此之前不给关节目标、旧 ID 或任何续期。
      const auto stamp = state.feedback_stamp;
      if (stamp <= 0ns || stamp < fb.last_stamp) {
        status_.error = -ESTALE;
        home_event(status_.returning, " 已取消，停车反馈时间无效");
        Reset();
        return status_;
      }
      if (fb.saw_idle && state.busy) {
        home_event(status_.returning, " 已取消，停车后出现其他运动");
        Reset();
        return status_;
      }
      if (stamp > fb.last_stamp) {
        fb.last_stamp = stamp;
        if (stamp > rejoin_.stopped_after && !state.busy) fb.saw_idle = true;
        if (state.busy || !state.can_home || stamp <= rejoin_.stopped_after) {
          fb.stable_samples = 0;
        } else {
          if (!fb.stable_samples) fb.stable_since = stamp;
          ++fb.stable_samples;
        }
      }
      if (fb.stable_samples < 3 || stamp - fb.stable_since < 40ms ||
          !state.ready || state.busy || !state.can_home || batch.empty() ||
          rejoin_.clean < 2) return status_;
      if (at_home(status_.returning)) {
        home_event(status_.returning, " 已到位");
        Reset();
        return status_;
      }
      {
        std::lock_guard<std::mutex> lock(mutex_);
        if (!frames_.empty()) return status_;
      }
      // 目标和选臂保持不变。MoveHome 再读实测状态，首次发布使用新 ID。
      status_.error = robot_.MoveHome(status_.returning);
      if (!status_.error) {
        owns_motion_ = true;
        std::lock_guard<std::mutex> lock(mutex_);
        status_.error = frames_.empty() ? robot_.RefreshHome(status_.frame.stamp)
                                        : -ECANCELED;
      }
      if (status_.error) {
        home_event(status_.returning, " 已取消，继续回位前校验失败");
        Reset();
        return status_;
      }
      const auto requested = fb.requested;
      const auto pauses = fb.pauses;
      fb = {};
      fb.requested = requested;
      fb.pauses = pauses;
      fb.start = now;
      fb.last_stamp = stamp;
      rejoin_ = {};
      home_event(status_.returning, " 输入恢复，已停稳，继续回位");
      return status_;
    }
    if (model.relative_hand_pose) {
      using Result = HomeFeedback::Result;
      const auto result =
          home_feedback_.Observe(state, at_home(status_.returning), now);
      if (result == Result::settling) {
        if (owns_motion_) {
          // tracking 清零仅表示不再执行轨迹。立即撤销许可，等待期间不再续期。
          status_.error = robot_.StopMotion();
          if (status_.error) {
            home_event(status_.returning, " 已取消，关闭回位请求失败");
            Reset();
          } else {
            owns_motion_ = false;
            home_event(status_.returning, " 跟踪已结束，等待关节停稳");
          }
        }
        return status_;
      }
      if (result != Result::running) {
        if (result == Result::reached) {
          home_event(status_.returning, " 已到位");
        } else if (result == Result::missed) {
          status_.error = -EIO;
          home_event(status_.returning, " 关节已停稳，尚未到位");
        } else if (result == Result::no_start) {
          status_.error = -ETIMEDOUT;
          home_event(status_.returning, " 未确认启动，未收到运行反馈");
        } else if (result == Result::stale) {
          status_.error = -ESTALE;
          home_event(status_.returning, " 已取消，反馈时间无效或倒退");
        } else {
          status_.error = -ETIMEDOUT;
          home_event(status_.returning, " 等待停稳超时，未确认到位");
        }
        Reset();
        return status_;
      }
    }
    if (!batch.empty()) {
      if (real) {
        // Do not refresh past a pending disconnect, grip or cancel edge.
        std::lock_guard<std::mutex> lock(mutex_);
        if (!frames_.empty()) return status_;
      }
      const int rc = robot_.RefreshHome(status_.frame.stamp);
      if (rc) {
        home_event(status_.returning, " 已取消，续期失败");
        if (real) status_.home_event += "，错误码=" + std::to_string(rc);
        status_.error = rc;
        Reset();
      }
    }
    return status_;
  }
  // 有新输入在处理期间到达时，留给下次循环处理，避免越过已接收的松手事件。
  {
    std::lock_guard<std::mutex> lock(mutex_);
    if (!frames_.empty()) {
      home_event(home, " 未启动，有更新的手柄输入待处理");
      return status_;
    }
  }
  if (!home.empty() && !state.busy) {
    for (const auto i : home)
      if (!status_.frame.hands.count(model.arms[i].hand)) return status_;
    if (!state.ready || !at_home(home)) {
      const auto frame = status_.frame;
      Reset();
      status_.error = robot_.MoveHome(home);
      if (!status_.error) {
        owns_motion_ = true;
        status_.frame = frame;
        status_.input_age_ms =
            std::chrono::duration<double, std::milli>(now - frame.stamp)
                .count();
        status_.returning = home;
        home_feedback_ = HomeFeedback{};
        home_feedback_.requested = home_feedback_.start = now;
        home_feedback_.last_stamp = state.feedback_stamp;
        const int rc = robot_.RefreshHome(frame.stamp);
        if (rc) {
          home_event(home, " 首次发送失败");
          if (real) status_.home_event += "，错误码=" + std::to_string(rc);
          status_.error = rc;
          Reset();
        } else {
          home_event(home, " 请求已发送");
        }
      } else {
        home_event(home, " 未启动，驱动拒绝");
        if (real) status_.home_event += "，错误码=" + std::to_string(status_.error);
      }
    } else {
      home_event(home, " 已在预设位置");
    }
    return status_;
  }
  if (!status_.ready) return status_;
  CartesianTarget targets;
  ArmSelection changed;
  bool initial_target = false;
  bool refresh = false;
  const auto period = now - last_command_;
  // 话题模式由 SDK 定时发布。收到新手柄帧立即交给驱动，避免两个时钟重复限频。
  if (!status_.braking &&
      (model.servo_topic ? (fresh_input_ && now > last_command_)
                         : period >= std::chrono::duration<double>(
                                         1. / config_.frequency_hz))) {
    // 缺失侧是唯一握持侧时也要立即用固定位置取代旧指令。
    refresh = model.servo_topic && owns_motion_ && !reanchor_.empty();
    targets = state.poses;
    for (std::size_t i = 0; i < hands_.size(); ++i) {
      auto& h = hands_[i];
      if (!h.target) {
        if (h.hold) targets[i] = *h.hold;
        continue;
      }
      refresh |= fresh_input_ && owns_motion_ &&
                 (model.servo_topic || state.busy) && !status_.target_rejected;
      targets[i] = *h.target;
      initial_target |= !h.reference;
      const auto& reference = h.reference ? *h.reference : state.poses[i];
      if ((targets[i].matrix() - reference.matrix()).cwiseAbs().maxCoeff() >=
          1e-5)
        changed.push_back(i);
    }
  }
  if (initial_target || refresh || !changed.empty()) {
    fresh_input_ = false;
    last_command_ = now;
    ArmSelection active;
    if (model.independent_arms) {
      for (std::size_t i = 0; i < hands_.size(); ++i) {
        const auto& h = hands_[i];
        if (h.engaged && h.target && h.last_tracked == status_.frame.stamp &&
            !status_.tracking.at(model.arms[i].hand).active)
          active.push_back(i);
      }
    }
    if (model.relative_hand_pose)
      robot_.SetClientTimeMs(status_.frame.client_time_ms);
    status_.error = robot_.ServoLine(targets, 1. / config_.frequency_hz,
                                     status_.frame.stamp + timeout, reanchor_,
                                     active);
    reanchor_.clear();
    if (!model.servo_topic && status_.error &&
        model.target_rejection_codes.count(status_.error)) {
      // 双臂作为一个请求提交。只回退目标，保留手柄当前采样点，反向时立即生效。
      // 上一条已受理的运动仍归本会话所有，松手、断连和超时仍须停止它。
      for (std::size_t i = 0; i < hands_.size(); ++i) {
        auto& h = hands_[i];
        if (!h.target) continue;
        // 服务只报告整组目标失败，按本帧发生变化的手柄提示。
        if (!h.next_haptic &&
            (changed.empty() ||
             std::find(changed.begin(), changed.end(), i) != changed.end())) {
          h.next_haptic = now;
        }
        // 短指令可能在两个反馈周期内完成，未观察到 busy 边沿时也应
        // 从已完成的实测位姿恢复，不能继续叠加被拒绝的偏移。
        if (!h.reference || state.finished) h.reference = state.poses[i];
        h.world.Align(*h.reference);
        h.target = h.reference;
      }
      status_.target_rejected = true;
    } else {
      // 通信异常时新请求可能已受理，保留原有的主动停止逻辑。
      owns_motion_ = true;
      if (status_.error) {
        status_.interruption = "跟随目标提交失败";
        Reset();
        return status_;
      }
      status_.target_rejected = false;
      ++status_.accepted;
      for (std::size_t i = 0; i < hands_.size(); ++i) {
        auto& h = hands_[i];
        if (!h.target) h.hold = targets[i];
        h.reference = h.target;
        h.next_haptic.reset();
      }
    }
  }
  // 整批校验通过后只提交最新一帧。握住侧键本身不改变开度，
  // 双臂停车等待期间，另一侧已接管的夹爪仍需要最新扳机帧，不允许新接管。
  if (model.gripper_enabled && !batch.empty() && !status_.target_rejected) {
    const auto expires =
        status_.frame.stamp + std::min(kInputBrakeDelay, timeout);
    for (std::size_t i = 0; i < hands_.size(); ++i) {
      auto& hand = hands_[i];
      const auto& arm = model.arms[i];
      if (!hand.engaged || status_.tracking.at(arm.hand).active ||
          hand.last_tracked != status_.frame.stamp || expires <= now)
        continue;
      const auto closure = status_.closure.at(arm.hand);
      if (!hand.gripper_active && (status_.braking || closure < .01)) continue;
      if (!robot_.SetGripper({arm.name, closure, expires}))
        hand.gripper_active = true;
    }
  }
  if (status_.braking) return status_;
  // 话题模式只在整批新输入通过校验后提示。同步驱动可在持续拒绝时
  // 独立计时，恢复成功的当帧不再振动。
  if ((model.servo_topic && !batch.empty() && owns_motion_) ||
      status_.target_rejected) {
    for (std::size_t i = 0; i < hands_.size(); ++i) {
      auto& h = hands_[i];
      auto& due = model.servo_topic ? h.reach_pulse : h.next_haptic;
      if (!h.engaged || !due || now < *due ||
          (model.servo_topic && h.last_tracked != status_.frame.stamp))
        continue;
      ++status_.haptic_events.at(model.arms[i].hand);
      due = now + 400ms;
    }
  }
  return status_;
}
}  // namespace modi_vr_teleop
