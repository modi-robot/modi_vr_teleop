/**
 * @class modi_vr_teleop::VrTeleopNode
 * @brief 装配 ROS 2 遥操作节点。
 * @details 拥有驱动、控制器和头显服务，向 ROS 发布诊断、关节和手柄位姿。
 * @par 线程约束
 * SDK 唤醒控制线程，网络线程只提交输入，ROS 定时器读取快照。
 */
#ifndef MODI_VR_TELEOP_VR_TELEOP_NODE_HPP_
#define MODI_VR_TELEOP_VR_TELEOP_NODE_HPP_

#include <atomic>
#include <diagnostic_msgs/msg/diagnostic_array.hpp>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <mutex>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/joint_state.hpp>
#include <thread>

#include "communication/teleop_trace.hpp"
#include "control/teleop_controller.hpp"
#include "robot/robot_factory.hpp"

namespace modi_vr_teleop {
class WebSocketServer;
class VrTeleopNode final : public rclcpp::Node {
 public:
  /**
   * @brief 创建节点和驱动，绑定头显服务。
   * @param[in] factory 已注册的驱动工厂。
   * @param[in] web_root 已安装的网页目录。
   */
  VrTeleopNode(RobotFactory factory, const std::string& web_root);

  /**
   * @brief 先停止接收网络输入，再停止本会话的运动并释放驱动。
   */
  ~VrTeleopNode() override;

 private:
  /// @brief 仅向预先启动的本地录制器发送诊断样本。
  TeleopTrace trace_;

  /// 节点退出先停止运动，再等待诊断写线程刷盘。
  ControlStats cycle_stats_;

  /// 当前驱动。
  std::unique_ptr<RobotInterface> robot_;

  /// 控制状态机。
  std::unique_ptr<TeleopController> control_;

  /// @brief 头显通信服务。
  std::unique_ptr<WebSocketServer> server_;

  /// 各手柄位姿发布器。
  std::map<std::string,
           rclcpp::Publisher<geometry_msgs::msg::PoseStamped>::SharedPtr>
      poses_;

  /// 实测关节状态发布器。
  rclcpp::Publisher<sensor_msgs::msg::JointState>::SharedPtr joints_;

  /// 节点诊断发布器。
  rclcpp::Publisher<diagnostic_msgs::msg::DiagnosticArray>::SharedPtr
      diagnostics_;

  /// 控制线程退出标记，销毁时由节点设置。
  std::atomic<bool> stopping_{false};

  /// 消费 SDK 周期和手柄输入，串行发起停止与回位。
  std::thread worker_;

  /// 仅保护状态快照复制，任何 SDK 或 ROS 调用都在锁外执行。
  std::mutex snapshot_mutex_;

  /// 头显和 ROS 发布定时器共享的最新状态。
  TeleopStatus snapshot_;

  /// 仅用于 50 Hz 状态回传的定时器。
  rclcpp::TimerBase::SharedPtr timer_;

  /// 已发布的手柄帧时间。
  std::chrono::steady_clock::time_point last_frame_{};

  /// 下一次诊断时间。
  std::chrono::steady_clock::time_point diag_{};
};
}  // namespace modi_vr_teleop
#endif
