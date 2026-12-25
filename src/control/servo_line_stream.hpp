/**
 * @class modi_vr_teleop::ServoLineStream
 * @brief 在 SDK 周期线程中按本机接收时刻重采样整组末端目标。
 * @details 最多保存八个带时间戳的目标，迟到的采样从已输出的位姿平滑衔接。
 * @par 线程约束
 * 控制线程更新或撤销，SDK 线程采样，调用方持有同一把锁。
 */
#ifndef MODI_VR_TELEOP_CONTROL_SERVO_LINE_STREAM_HPP_
#define MODI_VR_TELEOP_CONTROL_SERVO_LINE_STREAM_HPP_

#include <chrono>
#include <deque>
#include <utility>

#include "robot/robot_types.hpp"

namespace modi_vr_teleop {
class ServoLineStream {
 public:
  /** @brief 配置插值延时和手柄输入时限。
   * @param[in] delay_ms 重采样向前回看的毫秒数，范围 0 到 15。
   * @param[in] timeout_ms 与控制器一致的输入超时，单位毫秒。
   * @throws std::invalid_argument 延时超出范围或达到输入超时。
   */
  explicit ServoLineStream(const int& delay_ms = 12,
                           const int& timeout_ms = 100);

  /** @brief 加入完整目标，首次从实测位姿插值。
   * @param[in] target 按 SDK 顺序排列的末端目标。
   * @param[in] measured 对应的实测位姿。
   * @param[in] period 发送周期，单位秒。
   * @param[in] expires 原始手柄输入失效的单调时刻。
   * @param[in] reanchor 立即固定到当前目标的臂索引，不影响其他臂。
   * @return 输入无效时清空历史并返回 false。
   */
  bool Update(const CartesianTarget& target, const CartesianTarget& measured,
              const double& period,
              const std::chrono::steady_clock::time_point& expires,
              const ArmSelection& reanchor = {});

  /** @brief 按本机时间插值，无后续帧时保持，达到制动时限后立刻停发。
   * @param[in] now 当前单调时刻。
   * @return 借用至下次流操作，空数组表示停发。
   */
  const CartesianTarget& Sample(
      const std::chrono::steady_clock::time_point& now);

  /** @brief 同时撤销当前目标和插值历史。 */
  void Reset();

 private:
  /// 控制器统一使用的输入超时时长。
  std::chrono::milliseconds timeout_;

  /// 相对当前时刻的插值延时。
  std::chrono::milliseconds delay_;

  /// 按接收时间排列的插值节点，队首可以是实测或已输出的衔接点。
  std::deque<std::pair<std::chrono::steady_clock::time_point, CartesianTarget>>
      history_;

  /// SDK 线程上一次实际采样的位姿。
  CartesianTarget output_;

  /// 上一次采样对应的插值时刻，清空后为零。
  std::chrono::steady_clock::time_point sampled_{};
};
}  // namespace modi_vr_teleop
#endif
