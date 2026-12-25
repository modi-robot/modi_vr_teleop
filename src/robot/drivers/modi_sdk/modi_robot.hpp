/**
 * @class modi_vr_teleop::ModiRobot
 * @brief 通过 MODI SDK 实现单臂或双臂跟随、回位和状态反馈。
 * @details 持有 SDK 客户端、单臂或双臂模型和状态快照，运行模式由 MODI
 * 系统决定。
 * @par 线程约束
 * SDK 周期线程收发话题，控制线程写入目标并串行调用停止、回位服务。
 * 夹爪动作只通过话题发布。各线程通过互斥量交接快照和目标，调用服务前释放锁。
 */

/**
 * @struct modi_vr_teleop::ModiRobot::GripperState
 * @brief 每臂独立的夹爪目标、截止时刻和优先停止状态。
 * @details 由控制线程写入最新值，SDK
 * 周期线程合并为一帧发送，均由驱动互斥量保护。
 */
#ifndef MODI_VR_TELEOP_ROBOT_DRIVERS_MODI_MODI_ROBOT_HPP_
#define MODI_VR_TELEOP_ROBOT_DRIVERS_MODI_MODI_ROBOT_HPP_

#include <condition_variable>
#include <cstdint>
#include <memory>
#include <mutex>
#include <vector>

#include "communication/teleop_trace.hpp"
#include "control/servo_line_stream.hpp"
#include "control/stream_timing.hpp"
#include "robot/robot_interface.hpp"
namespace modi_sdk {
class RobotClient;
}
namespace modi_vr_teleop {
class ModiRobot final : public RobotInterface {
 public:
  /**
   * @brief 创建尚未连接的驱动。
   */
  ModiRobot();

  /**
   * @brief 关闭客户端。
   */
  ~ModiRobot() override;

  /**
   * @brief 连接机器人并校验模型，配置错误时抛出异常。
   * @param[in] config 驱动配置。
   * @return 初始化是否成功。
   */
  bool Initialize(const RobotConfig& config) override;

  /**
   * @brief 停止回调并释放会话。
   */
  void Shutdown() override;

  /** @brief 等待 SDK 完成当周期收发，两周期未通知时检查超时，最长等待 50 ms。
   */
  void WaitForControlCycle() override;

  /**
   * @brief 读取本次会话的模型。
   * @return 由驱动持有的模型描述。
   */
  const RobotDescription& GetDescription() const override;

  /**
   * @brief 复制最新反馈。
   * @param[out] state 成功时写入状态快照。
   * @return 零表示数据完整且未超时。
   */
  int ReadState(RobotState& state) override;

  /**
   * @brief 提交世界系末端目标，话题驱动只更新最新目标。
   * @param[in] target 按模型臂顺序排列的目标。
   * @param[in] period 伺服目标发送周期，单位秒。
   * @param[in] expires 原始手柄帧失效时刻，使用单调时钟。
   * @param[in] reanchor 需清除旧插值轨迹的机械臂索引。
   * @return 零表示已提交，否则为错误码。
   */
  int ServoLine(const CartesianTarget& target, const double& period,
                const std::chrono::steady_clock::time_point& expires,
                const ArmSelection& reanchor = {},
                const ArmSelection& active = {}) override;

  /**
   * @brief 请求选定机械臂回位。
   * @param[in] arms 选中的机械臂索引。
   * @return 零表示受理，否则为错误码。
   */
  int MoveHome(const ArmSelection& arms) override;

  /**
   * @brief 停止本会话发起的运动。
   * @return 零表示成功，否则为错误码。
   */
  int StopMotion() override;

  /**
   * @brief 提交有时效的夹爪闭合量，覆盖尚未处理的旧目标。
   * @param[in] command 夹爪指令。
   * @return 零表示已提交，否则为错误码。
   */
  int SetGripper(const GripperCommand& command) override;

  /**
   * @brief 取消待发送目标，优先停止本会话已控制的夹爪。
   * @param[in] arm_name 机械臂名称。
   * @return 零表示本地已受理，否则为错误码。
   */
  int StopGripper(const std::string& arm_name) override;

 private:
  /// @brief 停止请求跨三个 SDK 周期发送，避免单个尽力交付报文丢失。
  static constexpr int kStopFrames = 3;

  struct GripperState {
    /// @brief 最近一次手柄扳机的闭合量。
    double closure{0.};

    /// @brief 已经发送过动作，本次握持结束时须停止。
    bool sent{false};

    /// @brief 力控使用独立按下和松开阈值，区间内维持上一动作。
    bool closing{false};

    /// @brief 优先发送的停止帧数，覆盖短暂丢包。
    int stops{0};

    /// @brief 当前扳机帧的失效时刻，按单调时钟计。
    std::chrono::steady_clock::time_point expires{};
  };

  /// @brief 按模型臂顺序保存，关闭夹爪功能时为空。
  std::vector<GripperState> grippers_;

  /// @brief 关闭驱动时等待活动夹爪提交停止帧。
  std::condition_variable gripper_stopped_;

  /// @brief 退出期间禁止提交新的夹取目标。
  bool gripper_shutdown_{false};

  /// @brief 仅向预先启动的本地录制器发送诊断样本。
  TeleopTrace trace_;

  /// @brief 仅启用录制时按模型布局预分配，由 SDK 反馈回调独占写入。
  std::vector<double> trace_feedback_;

  /// 已通过模型校验的单臂或双臂布局。
  RobotDescription description_;

  /// 保护反馈、发布流及其错误状态。
  std::mutex mutex_;

  /// 首次收到 SDK 发布的有序关节归属后唤醒初始化线程。
  std::condition_variable layout_received_;

  /// SDK 完成本拍收发后通知控制线程，丢弃未消费的重复通知。
  std::condition_variable cycle_;

  /// 至少有一个新周期可处理。
  bool cycle_ready_{false};

  /// SDK 返回的关节顺序。
  std::vector<std::string> layout_joints_;

  /// SDK 返回的机械臂顺序。
  std::vector<std::string> layout_arms_;

  /// 各关节所属臂。
  std::vector<std::string> layout_owners_;

  /// 订阅到的分组是否已通过模型校验。
  bool layout_ready_{false};

  /// 订阅线程的最新完整反馈。
  RobotState feedback_;

  /// 最早一项反馈的单调时间，零表示缺失。
  std::uint64_t received_ms_{0};

  /// 反馈超时，单位为毫秒。
  int timeout_ms_{200};

  /// 控制线程提交整组目标，SDK 发布回调独立采样。
  ServoLineStream stream_;

  /// SDK 线程记录有效写入时刻。
  StreamTiming timing_;

  /// 驱动从输入截止时刻还原接收时刻所用的超时时长。
  std::chrono::milliseconds input_timeout_{100};

  /// 当前有效目标的原始输入接收时刻。
  std::chrono::steady_clock::time_point input_stamp_{};

  /// 上一拍有效写入时的输入年龄，单位毫秒。
  double input_age_ms_{-1.};

  /// 目标发布周期，单位秒，启动后只读。
  double servo_period_{0.};

  /// 已填充发布槽的有效样本数。
  std::uint64_t servo_samples_{0};

  /// SDK 本地写入错误，控制线程执行停止时清除。
  int publish_error_{0};

  /// 本周期的 ServoLine 正等待 SDK 出队。
  bool publishing_{false};

  /// SDK 完成本周期出队后唤醒正在停止的控制线程。
  std::condition_variable published_;

  /// 当前受理的指令是否为回位。
  bool homing_{false};

  /// 最后声明，在回调依赖的成员之前析构。
  std::unique_ptr<modi_sdk::RobotClient> client_;
};
}  // namespace modi_vr_teleop
#endif
