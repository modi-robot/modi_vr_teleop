// SPDX-License-Identifier: Apache-2.0
// 改编自 vr-teleop-kit 的 core/pose_mapping.py。modi_vr_teleop
// 贡献者将增量映射移植到 C++ 和 Eigen。

/**
 * @struct modi_vr_teleop::ControllerSample
 * @brief 一只手柄在本帧的输入。
 * @details 仅为跟踪且有效的手柄构造。
 */

/**
 * @struct modi_vr_teleop::QuestFrame
 * @brief 一次头显采样。
 * @details 记录本机单调时钟和按侧别组织的有效手柄。
 */

/**
 * @struct modi_vr_teleop::ControlConfig
 * @brief 公共控制参数。
 * @details 定义缩放、周期和输入时限。
 */

/**
 * @class modi_vr_teleop::PoseMapper
 * @brief 将单手增量映射到世界轴，输出握持以来的相对位姿。
 * @details 保存握持起点的坐标变换和累积位姿。
 * @par 线程约束
 * 由控制线程独占。
 */
#ifndef MODI_VR_TELEOP_CONTROL_POSE_MAPPER_HPP_
#define MODI_VR_TELEOP_CONTROL_POSE_MAPPER_HPP_

#include <Eigen/Geometry>
#include <chrono>
#include <map>
#include <set>
#include <string>

namespace modi_vr_teleop {
struct ControllerSample {
  /// 手腕在 WebXR 空间的位姿。
  Eigen::Isometry3d pose{Eigen::Isometry3d::Identity()};

  /// 侧握键。
  bool grip{false};

  /// 摇杆按下。
  bool stick{false};

  /// 精细控制按钮。
  bool precision{false};

  /// 扳机闭合比例。
  double trigger{0};
};
struct QuestFrame {
  /// 本地接收时间。
  std::chrono::steady_clock::time_point stamp;

  /// 头显绕竖直轴的方位角，单位为弧度。
  double yaw{0};

  /// 按左右手标识索引的有效输入。
  std::map<std::string, ControllerSample> hands;

  /// 本帧各侧不可用的原因，来自协议校验。
  std::map<std::string, std::string> tracking_errors;

  /// 位姿无效时仍明确上报松开的侧握键，仅用于立即停止。
  std::set<std::string> released;

  /// 可选 WebXR 发送时刻，单位 ms。用于计算滤波采样间隔，0 表示缺失。
  double client_time_ms{0.};

  /// 仅新版 WebXR 在用户明确选择真机后标记，不能代替 TLS 配对和硬件确认。
  bool real_control{false};
  std::string selected_robot;

  /// 旧版真机网页提示“禁用回位”，不得将其已上报的普通按键解释为回位。
  bool stick_home{false};

  /// 任一侧上报侧握键按下，即使位姿无效也可取消真机回位。
  bool grip_pressed{false};

  /// 仅诊断摇杆点击，左 1、右 2。无有效位姿时严禁据此启动或续期运动。
  unsigned raw_sticks{0};
  /// 只有显示夹爪功能的新版真机页面才能确认本帧允许扳机控制。
  bool gripper_control{false};

  /// 只有 WebXR 明确报告推算位姿、该侧握键仍按下且摇杆已松开时置位。
  /// 仅用于保留既有握持，不提供位姿，也不允许新建握持或续期运动。
  unsigned emulated_grips{0};
  unsigned emulated_precision{0};
};
struct ControlConfig {
  /// 平移增益。
  double position_scale{1};

  /// @brief 手柄转角到末端目标转角的比例。
  double rotation_scale{1.};

  /// 精细控制增益。
  double precision_scale{0.25};

  /// 控制、反馈及伺服目标的统一频率，单位 Hz。
  double frequency_hz{200};

  /// 输入超时，单位为毫秒。
  int timeout_ms{100};

  /// One Euro 静止截止频率，单位 Hz，零表示关闭滤波。
  double min_cutoff_hz{5.};

  /// 平移速度每增加 1 m/s 时增加的截止频率，单位 Hz。
  double position_beta{80.};

  /// 角速度每增加 1 rad/s 时增加的截止频率，单位 Hz。
  double rotation_beta{8.};

  /// 速度估计的低通截止频率，单位 Hz。
  double derivative_cutoff_hz{5.};
};
class PoseMapper {
 public:
  /**
   * @brief 锁定头显朝向和手柄起点，清零相对位姿。
   * @param[in] sample 手柄输入。
   * @param[in] yaw 头显偏航角，单位为弧度。
   * @param[in] config 控制参数。
   */
  void Engage(const ControllerSample& sample, const double& yaw,
              const ControlConfig& config);

  /// 按握持时锁定的坐标系和倍率累计位姿。ROS 直接发送该相对位姿。
  Eigen::Isometry3d Advance(const ControllerSample& sample);

 private:
  /// 握持时确定的坐标变换。
  Eigen::Matrix3d axes_;

  /// 上一帧手柄位姿。
  Eigen::Isometry3d previous_;

  /// 映射后的累积位姿。
  Eigen::Isometry3d target_;

  /// 平移倍率。
  double translation_gain_{1};

  /// 旋转倍率。
  double rotation_gain_{1};
};
}  // namespace modi_vr_teleop
#endif
