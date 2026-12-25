/**
 * @class modi_vr_teleop::MockRobot
 * @brief 记录控制器的调用。
 * @details 可配置臂数和关节数，不连接任何设备。
 */
#ifndef MODI_VR_TELEOP_TEST_MOCK_ROBOT_HPP_
#define MODI_VR_TELEOP_TEST_MOCK_ROBOT_HPP_

#include <functional>

#include "robot/robot_interface.hpp"

namespace modi_vr_teleop {
class MockRobot final : public RobotInterface {
 public:
  /**
   * @brief 建立测试模型。
   * @param[in] count 机械臂数量。
   * @param[in] dof 每臂关节数。
   */
  explicit MockRobot(const int& count = 2, const int& dof = 7);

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
  void SetClientTimeMs(double ms) override { client_times_ms.push_back(ms); }
  std::vector<double> client_times_ms;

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
  int RefreshHome(std::chrono::steady_clock::time_point input) override {
    home_updates.push_back(input);
    return home_error;
  }
  std::vector<std::chrono::steady_clock::time_point> home_updates;
  int home_error = 0;

  /**
   * @brief 停止本会话发起的运动。
   * @return 零表示成功，否则为错误码。
   */
  int StopMotion() override;

  /**
   * @brief 设置夹爪闭合量。
   * @param[in] command 夹爪指令。
   * @return 零表示成功，否则为错误码。
   */
  int SetGripper(const GripperCommand& command) override;

  /**
   * @brief 停止对应夹爪。
   * @param[in] arm_name 机械臂名称。
   * @return 零表示成功，否则为错误码。
   */
  int StopGripper(const std::string& arm_name) override;
  RobotDescription model;
  RobotState state;
  int feedback_error = 0;
  int follow_error = 0;
  int stop_error = 0;
  int stops = 0;

  /// @brief 测试机械臂停车等待时到达的网络帧。
  std::function<void()> during_stop;

  std::vector<CartesianTarget> goals;

  /// 本次测试提交的伺服周期。
  std::vector<double> periods;

  /// 各次提交中需要清除插值历史的臂。
  std::vector<ArmSelection> reanchors;
  std::vector<ArmSelection> active_arms;

  /// 每次提交的原始输入失效时间。
  std::vector<std::chrono::steady_clock::time_point> deadlines;
  std::vector<ArmSelection> homes;

  /// 按提交顺序记录各侧夹爪目标。
  std::vector<GripperCommand> gripper_commands;

  /// 各次夹爪停止请求的机械臂名称。
  std::vector<std::string> gripper_stops;
};
}  // namespace modi_vr_teleop
#endif
