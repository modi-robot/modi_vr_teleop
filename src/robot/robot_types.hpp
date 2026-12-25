/**
 * @struct modi_vr_teleop::GripperConfig
 * @brief 保存夹爪开度模式和力控夹取模式的参数。
 * @details 节点读取启动配置，驱动校验后按值交给 SDK 发布回调。
 */

/**
 * @struct modi_vr_teleop::RobotConfig
 * @brief 驱动的启动配置。
 * @details 节点装配参数后交给工厂创建的驱动。
 */

/**
 * @struct modi_vr_teleop::ArmDescription
 * @brief 一只手柄到机械臂的映射。
 * @details 记录关节范围、手柄侧别和回位角度。
 */

/**
 * @struct modi_vr_teleop::RobotDescription
 * @brief 已验证的模型布局。
 * @details 关节和机械臂顺序与反馈一致。
 */

/**
 * @struct modi_vr_teleop::RobotState
 * @brief 同一采样周期的状态快照。
 * @details 驱动校验反馈后交给控制器。
 */

/**
 * @struct modi_vr_teleop::GripperCommand
 * @brief 一侧夹爪的闭合目标。
 * @details 由手柄扳机产生。
 */
#ifndef MODI_VR_TELEOP_ROBOT_ROBOT_TYPES_HPP_
#define MODI_VR_TELEOP_ROBOT_ROBOT_TYPES_HPP_

#include <Eigen/Geometry>
#include <chrono>
#include <cstddef>
#include <cstdint>
#include <set>
#include <string>
#include <vector>

namespace modi_vr_teleop {
/// 手柄无新帧达到此时限时，发布线程独立停发，控制器请求减速停止。
constexpr std::chrono::milliseconds kInputBrakeDelay{50};

using CartesianTarget =
    std::vector<Eigen::Isometry3d>;  ///< 世界系末端位姿，平移单位为米。
using ArmSelection = std::vector<std::size_t>;  ///< 模型内的机械臂索引。

struct GripperConfig {
  /** @brief 校验模式、设备参数和扳机阈值，错误时抛出 std::invalid_argument。 */
  void Validate() const;

  /// @brief 双臂夹爪共用的目标发布频率，单位 Hz，停止不受该频率限制。
  double frequency_hz{20.};

  /// @brief position 按开度跟随，force 按阈值夹取和张开。
  std::string mode{"position"};

  /// @brief 开度模式的最小开度百分比。
  std::int64_t min_opening{1};

  /// @brief 开度模式的最大开度百分比。
  std::int64_t max_opening{100};

  /// @brief 开度模式速度百分比，与力度均为零时沿用设备参数。
  std::int64_t position_speed{0};

  /// @brief 开度模式的 Modbus 力度寄存器原始值。
  std::int64_t position_force{0};

  /// @brief 夹取速度百分比。
  std::int64_t catch_speed{30};

  /// @brief 夹取阈值，单位 gf。
  std::int64_t force_gf{100};

  /// @brief 力控松开食指时的张开速度百分比。
  std::int64_t release_speed{30};

  /// @brief 是否使用设备连续夹取命令。
  bool continuous{false};

  /// @brief 触发夹取的扳机闭合量。
  double press_threshold{0.5};

  /// @brief 触发张开的扳机闭合量，须小于按下阈值。
  double release_threshold{0.2};
};

struct RobotConfig {
  std::string profile;  ///< ROS configuration URI, ignored by the SDK.
  /// @brief 机器人通信标识，用于选择目标实例。
  std::string robot_id;

  /// @brief 目标机器人所在的 DDS 域，负值表示尚未配置。
  std::int64_t domain_id{-1};

  /// 控制、反馈和 ServoLine 发布共用的 SDK 周期频率，单位 Hz。
  double frequency_hz{200};

  /// 最大反馈年龄，单位为毫秒。
  int feedback_timeout_ms{200};

  /// 原始手柄输入超时时限，与控制器保持一致，单位毫秒。
  int input_timeout_ms{100};

  /// 插值缓冲时长，单位毫秒。
  int interpolation_delay_ms{12};

  /// 是否允许驱动夹爪。
  bool enable_gripper{false};

  /// @brief 夹爪启用时使用的共用参数，左右臂分别维护扳机状态。
  GripperConfig gripper;

  /// 按机械臂分组的回位角度，单位为度。
  std::vector<std::vector<double>> home_deg;
};
struct ArmDescription {
  /// 驱动使用的机械臂名称。
  std::string name;

  /// 绑定的手柄侧别。
  std::string hand;

  /// 每个关节在 SDK 执行器数组中的下标，保留臂内顺序。
  std::vector<std::size_t> joint_indices;

  /// SDK 返回的对应末端名称。
  std::string end_effector;

  /// 各关节回位角度，单位为弧度。空表示该臂不支持手动回位。
  std::vector<double> home;

  /// 保留双侧状态和关节索引，仅指定侧允许建立握持。
  bool input_enabled{true};
};
struct RobotDescription {
  /** @brief 按 SDK 布局建立机械臂和手柄绑定，按侧别验证可选回位角度。
   * @param[in] names 按 SDK 顺序排列的臂名。
   * @param[in] tips 同序末端名称。
   * @param[in] owners 各执行器的归属臂。
   * @param[in] lower 各轴位置下限 rad。
   * @param[in] upper 各轴位置上限 rad。
   * @param[in] home_deg 左、右手动回位角度。
   * @throws std::invalid_argument 布局不一致或关节限位非法。
   */
  void BindArms(const std::vector<std::string>& names,
                const std::vector<std::string>& tips,
                const std::vector<std::string>& owners,
                const std::vector<double>& lower,
                const std::vector<double>& upper,
                const std::vector<std::vector<double>>& home_deg);

  /// 通过周期话题发送目标，提交成功只代表本地缓存已更新。
  bool servo_topic{false};

  /// @brief 允许握持手柄通过扳机控制本侧工具夹爪。
  bool gripper_enabled{false};

  /// 实际机器人型号。
  std::string model;

  /// 有序关节名称。
  std::vector<std::string> joints;

  /// 各臂布局。
  std::vector<ArmDescription> arms;

  /// 关节公共最大速度，单位为弧度每秒。
  double velocity{0};

  /// 关节公共最大加速度，单位为弧度每二次方秒。
  double acceleration{0};

  /// @brief 跟随相关的规划错误码，用于反馈提示和同步驱动的目标拒绝判断。
  std::set<int> target_rejection_codes;

  /// 支持独立提交左右臂握持状态，单侧松手可保留另一侧跟随。
  bool independent_arms{false};
  bool real_control{false};  ///< Require a fresh WebXR real-mode acknowledgement.

  /// 驱动的目标坐标约定。ROS 控制器接收相对握持基准的手柄位姿，SDK 接收世界系末端位姿。
  bool relative_hand_pose{false};
};
struct RobotState {
  /// 实测关节角，单位为弧度。
  std::vector<double> joints;

  /// 实测关节速度，单位为弧度每秒。
  std::vector<double> velocities;

  /// 实测末端位姿。
  CartesianTarget poses;

  /// 是否允许跟随。
  bool ready{false};

  /// 是否正在规划。
  bool busy{false};

  /// 仅 ROS 相对位姿跟随使用。目标过期通知和对应停止指令的实测确认。
  bool servo_expired{false};
  bool stop_settled{false};

  /// @brief 规划器已完成指令，短轨迹可能在两次反馈之间完成。
  bool finished{false};

  /// SDK 已成功写入发布槽的有效伺服帧数，不代表机器人已执行。
  std::uint64_t servo_samples{0};

  /// 最近一段有效发布期间 SDK 写入频率，单位 Hz。
  double servo_hz{0.};

  /// SDK 有效写入间隔的标准差，单位毫秒。
  double servo_jitter_ms{0.};

  /// 最近一次写入时距最新手柄帧到达的毫秒数，未发布时为负。
  double servo_input_age_ms{-1.};

  /// 当前反馈是否允许手动回位。
  bool can_home{false};

  /// 规划器错误码。
  int error{0};

  /// ROS 反馈源的采样时间。控制线程重复读取同一帧不能证明持续停稳。
  std::chrono::nanoseconds feedback_stamp{};
};
struct GripperCommand {
  /// 所属机械臂名称。
  std::string arm_name;

  /// 闭合量，零为全开，一为全闭。
  double closure{0};

  /// @brief 原始手柄样本的有效截止时刻，重复发布不会延长有效期。
  std::chrono::steady_clock::time_point expires{};
};
}  // namespace modi_vr_teleop
#endif
