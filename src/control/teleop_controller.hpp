/**
 * @struct modi_vr_teleop::TrackingLoss
 * @brief 记录一侧握持期间正在发生或最近一次结束的跟踪丢失。
 * @details 按实际缺失帧计数，时长从最后一次有效跟踪算起，供日志和状态回传使用。
 */

/**
 * @struct modi_vr_teleop::TeleopStatus
 * @brief 一次控制循环的对外状态。
 * @details 节点同时用于诊断、关节状态和头显回传。
 */

/**
 * @class modi_vr_teleop::TeleopController
 * @brief 处理离合边沿、回位和跟随。
 * @details 借用已初始化的机器人，独立维护各手柄的运动基准。
 * @par 线程约束
 * 网络线程提交帧，单个控制线程按顺序消费。单侧松手等待机械臂停车时，
 * 网络线程仅为另一侧已接管的夹爪更新有效输入。析构前须结束接收和控制。
 */

/**
 * @struct modi_vr_teleop::TeleopController::Hand
 * @brief 单臂离合状态。
 * @details 跟踪重新使能条件和最近提交目标。
 */
#ifndef MODI_VR_TELEOP_CONTROL_TELEOP_CONTROLLER_HPP_
#define MODI_VR_TELEOP_CONTROL_TELEOP_CONTROLLER_HPP_

#include <chrono>
#include <condition_variable>
#include <cstdint>
#include <deque>
#include <mutex>
#include <optional>

#include "control/one_euro_pose_filter.hpp"
#include "control/stream_timing.hpp"
#include "robot/robot_interface.hpp"
#include "robot/servo_line_target.hpp"

namespace modi_vr_teleop {
struct TrackingLoss {
  /// 此刻是否还在等待有效手柄输入。
  bool active{false};

  /// 本次缺失是否达到解除握持的时限。
  bool timed_out{false};

  /// 连续缺失帧数，不含控制线程空转的周期。
  std::uint64_t frames{0};

  /// 从最后一次有效跟踪到当前或本次事件结束的毫秒数。
  std::int64_t duration_ms{0};

  /// 最近一次缺失的具体原因。
  std::string reason;
};

struct TeleopStatus {
  /// 本周期机器人状态。
  RobotState robot;

  /// 最近一帧有效输入。
  QuestFrame frame;

  /// 有效手柄输入频率，单位 Hz。
  double input_hz{0.};

  /// 有效手柄输入间隔的标准差，单位毫秒。
  double input_jitter_ms{0.};

  /// 控制周期距最新手柄帧接收的毫秒数，无有效输入时为负。
  double input_age_ms{-1.};

  /// 已请求减速停止，等待新帧和机器人停稳后重新对齐。
  bool braking{false};

  /// 按手柄侧别保留当前或最近一次跟踪丢失的统计。
  std::map<std::string, TrackingLoss> tracking;

  /// 各侧扳机闭合量。
  std::map<std::string, double> closure;

  /// 各侧离合状态。
  std::map<std::string, bool> engaged;

  /// @brief 每侧的振动事件序号，跨控制周期保留，供头显去重。
  std::map<std::string, std::uint64_t> haptic_events;

  /// @brief 同步驱动拒绝了最近的跟随目标，仍可握持并调整目标。
  bool target_rejected{false};

  /// 正在回位的机械臂。
  ArmSelection returning;

  /// 仅在回位事件发生的周期输出，不作为控制或授权输入。
  std::string home_event;

  /// 是否可接收手柄控制。
  bool ready{false};

  /// 最近一次操作或通信错误。
  int error{0};

  /// @brief 本周期非主动松手引起的跟随中断原因，仅引用静态字符串。
  const char* interruption{nullptr};

  /// 驱动累计接收的目标数，话题模式不代表远端确认。
  std::uint64_t accepted{0};
};
class TeleopController {
 public:
  /**
   * @brief 绑定机器人并验证模型。
   * @param[in,out] robot 已连接的机器人，生命周期长于控制器。
   * @param[in] config 控制参数。
   */
  TeleopController(RobotInterface& robot, const ControlConfig& config);

  /**
   * @brief 提交一帧，空手柄表示跟踪丢失。
   * @param[in] frame 接收时刻已标记的输入。
   */
  void Submit(const QuestFrame& frame);

  /// 控制线程在 Tick 前调用。ROS 控制器收到新手柄帧或到看门狗周期即返回。
  void WaitForControlCycle();

  /**
   * @brief 按顺序处理输入并至多提交一次跟随。
   * @param[in] cycle_time 回放测试可传入单调时钟值，运行时默认在取帧后采时。
   * @return 本控制器持有的最新状态。
   */
  const TeleopStatus& Tick(
      const std::optional<std::chrono::steady_clock::time_point>& cycle_time =
          std::nullopt);

  /**
   * @brief 停止本会话发起的运动并要求重新握持。
   * @param[in] notify_fault 驱动明确报告故障时，停车后向握持侧提示一次。
   */
  void Reset(bool notify_fault = false);

 private:
  struct Hand {
    /// 手柄增量映射。
    PoseMapper mapper;

    /// 仅接收世界系目标的驱动使用。
    ServoLineTarget world;

    /// 当前手柄独立的原始位姿滤波状态。
    OneEuroPoseFilter filter;

    /// 当前握持最近一次有效跟踪的本机时刻，另一侧的帧不延长此时间。
    std::chrono::steady_clock::time_point last_tracked{};

    /// 已检测到有效松手。
    bool armed{false};

    /// 已检测到摇杆松开。
    bool stick_up{false};

    /// 已建立本次离合基准。
    bool engaged{false};

    /// 单侧遮挡期间逐帧核对该侧按键。恢复需连续两帧有效定位。
    bool grip_continuous{false};
    std::optional<ControllerSample> reacquiring;

    /// @brief 本次握持已提交过夹爪开度，松手或跟踪中断时需要停止。
    bool gripper_active{false};

    /// 本次握持的精细模式。
    bool precision{false};

    /// @brief 持续越界时该侧下次短振的单调时刻，恢复跟随或松手时清空。
    std::optional<std::chrono::steady_clock::time_point> next_haptic;

    /// @brief 话题模式下的首次或下次越界提示时刻。仅用于提示，不改变运动。
    std::optional<std::chrono::steady_clock::time_point> reach_pulse;

    /// @brief 手柄位置目标与实测末端位置之差的单位方向。
    Eigen::Vector3d reach_direction{Eigen::Vector3d::Zero()};

    /// @brief 开始观察受阻方向时的实测末端位置，单位 m。
    Eigen::Vector3d reach_origin{Eigen::Vector3d::Zero()};

    /// @brief 沿受阻方向从最远手柄位置回拉的距离，单位 m。
    double retreat{0.};

    /// 未握持时固定的末端，避免另一臂运动时重放反馈噪声。
    std::optional<Eigen::Isometry3d> hold;

    /// 有明显跟踪误差却没有运动的起始时刻。
    std::optional<std::chrono::steady_clock::time_point> stalled_since;

    /// 上次已观察到的运动位置。
    Eigen::Isometry3d progress_pose{Eigen::Isometry3d::Identity()};

    /// 受阻时保存超前方向，清除沿该方向继续累积的位移和旋转。
    Eigen::Vector3d blocked_translation{Eigen::Vector3d::Zero()};
    Eigen::Vector3d blocked_rotation{Eigen::Vector3d::Zero()};

    /// 运动边界提示状态。
    bool blocked{false};

    /// 最新有效跟随目标。
    std::optional<Eigen::Isometry3d> target;

    /// @brief 用于去重和恢复的最近提交目标，首次拒绝时取实测位姿。
    std::optional<Eigen::Isometry3d> reference;
  };
  /// 借用的机器人。
  RobotInterface& robot_;

  /// 控制参数。
  const ControlConfig config_;

  /// 当前对外状态。
  TeleopStatus status_;

  /// 按模型顺序保存的离合状态。
  std::vector<Hand> hands_;

  /// @brief 保护待处理帧和等待停车期间的夹爪输入授权。
  std::mutex mutex_;

  /// @brief 停车等待期间仍握持的夹爪下标，缺帧、松手或停车返回即清空。
  std::optional<std::size_t> held_gripper_;

  /// @brief 等待停车时最近一个已验证的手柄样本时间。
  std::chrono::steady_clock::time_point stopping_input_{};

  /// 网络线程写入的有界输入队列。
  std::deque<QuestFrame> frames_;
  std::condition_variable input_ready_;

  /// 仅控制线程维护。消费一批后保留一个 5 ms 周期，防止高频输入抢占。
  std::chrono::steady_clock::time_point heartbeat_{};
  bool consumed_input_{false};

  /// 控制线程按接收时刻更新，心跳和插值帧不计入。
  StreamTiming input_timing_;

  /// 下次提交时需要清除插值历史的臂，未受影响侧保留原轨迹。
  ArmSelection reanchor_;

  /// 本会话已请求运动，停止成功后清除。
  bool owns_motion_{false};

  /// 至少一个未用于续发的有效手柄采样。
  bool fresh_input_{false};

  /// 最近提交目标或请求停止的时刻。
  std::chrono::steady_clock::time_point last_command_{};

  /// 仅用于合并长按产生的重复诊断，不参与回位判定。
  unsigned last_raw_sticks_{0};

  // 只比较时钟差值，不能用头显时钟延长任何运动许可。
  struct Rejoin {
    using Time = std::chrono::steady_clock::time_point;
    Time since{};
    std::chrono::nanoseconds stopped_after{};
    double backlog_ms{};
    unsigned clean{}, samples{};
    // 持续握持的裸臂可在静止时核对同一连接中迟到的 XR 帧。
    bool verifying_grip{false}, caught_up{false};
    bool active() const { return since != Time{}; }
    bool Observe(const QuestFrame& prev, const QuestFrame& frame, Time now,
                 bool home);
  } rejoin_;

  /// 轨迹结束后仅检查实测反馈，不续发回位请求。
  struct HomeFeedback {
    enum class Result { running, settling, reached, missed, no_start, timeout, stale };
    Result Observe(const RobotState& state, bool at_goal,
                   std::chrono::steady_clock::time_point now);

    std::chrono::steady_clock::time_point start{}, idle_since{};
    std::chrono::nanoseconds last_stamp{}, stable_since{};
    unsigned stable_samples{0};
    // 仅允许本端在尚未到期且确认运行时主动分段。板端停机不可触发续动。
    std::chrono::steady_clock::time_point requested{};
    unsigned pauses{0};
    bool paused{false}, saw_idle{false};
    bool started{false}, stable_at_goal{false};
  } home_feedback_;
};
}  // namespace modi_vr_teleop
#endif
