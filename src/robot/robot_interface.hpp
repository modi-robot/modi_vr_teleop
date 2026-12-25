/**
 * @class modi_vr_teleop::RobotInterface
 * @brief 遥操作机器人接口。
 * @details 控制器借用驱动，节点拥有驱动实例。
 * @par 线程约束
 * 控制线程串行调用运动接口。话题驱动的机械臂停车等待期间，
 * 网络线程可为另一侧调用夹爪接口，驱动须同步目标和异步反馈。
 */
#ifndef MODI_VR_TELEOP_ROBOT_ROBOT_INTERFACE_HPP_
#define MODI_VR_TELEOP_ROBOT_ROBOT_INTERFACE_HPP_

#include <chrono>

#include "robot/robot_types.hpp"

namespace modi_vr_teleop {
class RobotInterface {
 public:
  /**
   * @brief 释放驱动资源。
   */
  virtual ~RobotInterface();

  /**
   * @brief 连接机器人并校验模型，配置错误时抛出异常。
   * @param[in] config 驱动配置。
   * @return 初始化是否成功。
   */
  virtual bool Initialize(const RobotConfig& config) = 0;

  /**
   * @brief 停止回调并释放会话。
   */
  virtual void Shutdown() = 0;

  /** @brief 等待下一控制周期，未提供时钟的驱动默认按 5 ms 轮询。 */
  virtual void WaitForControlCycle();

  /// 下一次 ServoLine 的可选手柄时间，单位 ms。不得用于续期或超时判断。
  virtual void SetClientTimeMs(double) {}

  /**
   * @brief 读取本次会话的模型。
   * @return 由驱动持有的模型描述。
   */
  virtual const RobotDescription& GetDescription() const = 0;

  /**
   * @brief 复制最新反馈。
   * @param[out] state 成功时写入状态快照。
   * @return 零表示数据完整且未超时。
   */
  virtual int ReadState(RobotState& state) = 0;

  /**
   * @brief 提交驱动约定的位姿目标，话题驱动只更新最新目标。
   * @param[in] target 按模型臂顺序排列的目标。
   * @param[in] period 伺服目标发送周期，单位秒。
   * @param[in] expires 原始手柄帧失效时刻，使用单调时钟。
   * @param[in] active 当前握持且跟踪有效的臂，独立控制驱动只跟随这些臂。
   * @param[in] reanchor 需重建握持基准或清除旧插值轨迹的机械臂索引。
   * @return 零表示已提交，否则为错误码。
   */
  virtual int ServoLine(const CartesianTarget& target, const double& period,
                        const std::chrono::steady_clock::time_point& expires,
                        const ArmSelection& reanchor = {},
                        const ArmSelection& active = {}) = 0;

  /**
   * @brief 请求选定机械臂回位。
   * @param[in] arms 选中的机械臂索引。
   * @return 零表示受理，否则为错误码。
   */
  virtual int MoveHome(const ArmSelection& arms) = 0;
  // The ROS driver sends the goal on the first frame and renews the same ID only
  // on fresh input. The native MODI backend owns its trajectory directly.
  virtual int RefreshHome(std::chrono::steady_clock::time_point) { return 0; }

  /**
   * @brief 停止本会话发起的运动。
   * @return 零表示成功，否则为错误码。
   */
  virtual int StopMotion() = 0;

  /**
   * @brief 提交有时效的夹爪闭合量，覆盖尚未处理的旧目标。
   * @param[in] command 夹爪指令。
   * @return 零表示成功，否则为错误码。
   */
  virtual int SetGripper(const GripperCommand& command) = 0;

  /**
   * @brief 取消待发送开度，优先停止本会话已控制的夹爪。
   * @param[in] arm_name 机械臂名称。
   * @return 零表示成功，否则为错误码。
   */
  virtual int StopGripper(const std::string& arm_name) = 0;
};
}  // namespace modi_vr_teleop
#endif
