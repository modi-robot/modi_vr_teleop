/**
 * @class modi_vr_teleop::StreamTiming
 * @brief 统计原始输入或 SDK 有效写入的实际频率和间隔抖动。
 * @details 用定长窗口记录最近一秒内的时间戳，不把断流期间计入下一段。
 * @par 线程约束
 * 单个实例由对应数据流的线程独占或由调用者加锁。
 */
#ifndef MODI_VR_TELEOP_CONTROL_STREAM_TIMING_HPP_
#define MODI_VR_TELEOP_CONTROL_STREAM_TIMING_HPP_

#include <array>
#include <chrono>
#include <cstddef>

namespace modi_vr_teleop {
class StreamTiming {
 public:
  /** @brief 记录一次真实输入或有效输出，忽略重复或倒退的时间戳。
   * @param[in] stamp 本机单调时刻。
   */
  void Observe(const std::chrono::steady_clock::time_point& stamp);

  /** @brief 读取最近一段的统计，样本不足或连续 100 ms 未更新时返回零。
   * @param[in] now 当前单调时刻。
   * @param[out] hz 每秒平均帧数。
   * @param[out] jitter_ms 帧间隔总体标准差，单位毫秒。
   */
  void Read(const std::chrono::steady_clock::time_point& now, double& hz,
            double& jitter_ms) const;

 private:
  /// 按单调时间顺序存放事件，最多保存 256 个。
  std::array<std::chrono::steady_clock::time_point, 256> stamps_{};

  /// 环形队列最早事件的下标。
  std::size_t first_{0};

  /// 有效时间戳数。
  std::size_t size_{0};

  /// 窗口内相邻间隔的平方和，单位毫秒平方。
  double squares_{0.};
};
}  // namespace modi_vr_teleop
#endif
