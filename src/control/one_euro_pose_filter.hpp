/**
 * @class modi_vr_teleop::OneEuroPoseFilter
 * @brief 基于单手平移速度和角速度自适应调整位姿低通截止频率。
 * @details 每次握持从原始位姿初始化，保留速度估计和上次输出。只处理位姿。
 * @par 线程约束
 * 每个手柄各持有一份状态，仅由控制线程访问。
 */
#ifndef MODI_VR_TELEOP_CONTROL_ONE_EURO_POSE_FILTER_HPP_
#define MODI_VR_TELEOP_CONTROL_ONE_EURO_POSE_FILTER_HPP_

#include "control/pose_mapper.hpp"

namespace modi_vr_teleop {
class OneEuroPoseFilter {
 public:
  /** @brief 重建握持或模式切换时的滤波基准。
   * @param[in] pose 未经滤波的手柄位姿。
   * @param[in] stamp 本机接收时刻。
   */
  void Reset(const Eigen::Isometry3d& pose,
             const std::chrono::steady_clock::time_point& stamp);

  /** @brief 根据相邻手柄帧的实际间隔更新速度并滤波。
   * @param[in,out] pose 手柄原始位姿，成功时替换为滤波后的位姿。
   * @param[in] stamp 本机接收时刻。
   * @param[in] config 已校验的滤波参数。
   * @param[in] sample_period_s 头显相邻采样的有效间隔，0 表示使用接收间隔。
   * @return 乱序、非有限输入或单帧跳变返回 false，不更新历史。
   */
  bool Apply(Eigen::Isometry3d& pose,
             const std::chrono::steady_clock::time_point& stamp,
             const ControlConfig& config, double sample_period_s = 0.);

 private:
  /// 最近一次原始手柄位姿。
  Eigen::Isometry3d raw_{Eigen::Isometry3d::Identity()};

  /// 上一帧滤波结果。
  Eigen::Isometry3d filtered_{Eigen::Isometry3d::Identity()};

  /// 低通后的平移速度，单位 m/s。
  Eigen::Vector3d velocity_{Eigen::Vector3d::Zero()};

  /// 低通后的角速度，单位 rad/s。
  Eigen::Vector3d angular_{Eigen::Vector3d::Zero()};

  /// 原始位姿对应的单调时刻。
  std::chrono::steady_clock::time_point stamp_{};
};
}  // namespace modi_vr_teleop
#endif
