/**
 * @class modi_vr_teleop::TeleopTrace
 * @brief 将观测样本非阻塞送往同一用户预先启动的本机录制脚本。
 * @details 独占 Unix 顺序分组套接字，单个样本对应一个报文，发送失败直接丢弃。
 * @par 线程约束
 * 构造后多个线程可以同时写入，全部调用结束后才能析构。
 */
#ifndef MODI_VR_TELEOP_COMMUNICATION_TELEOP_TRACE_HPP_
#define MODI_VR_TELEOP_COMMUNICATION_TELEOP_TRACE_HPP_

#include <array>
#include <atomic>
#include <chrono>
#include <cstddef>
#include <cstdint>
#include <initializer_list>
#include <string>
#include <thread>
#include <vector>

namespace modi_vr_teleop {
class TeleopTrace {
 public:
  /** @brief 启动时尝试连接，录制器缺席时保持禁用。 */
  enum class Source { sdk, node, ros };
  explicit TeleopTrace(Source source = Source::sdk) noexcept;

  /** @brief 关闭本对象持有的套接字。 */
  ~TeleopTrace();

  TeleopTrace(const TeleopTrace&) = delete;
  TeleopTrace& operator=(const TeleopTrace&) = delete;

  /** @brief 判断是否需要采集。
   * @return 启动时成功连接录制器时为真。
   */
  bool enabled() const noexcept { return fd_ >= 0; }

  /// SDK 录制保留原 17 个手柄字段。仅会话录制使用额外的 6 个字段。
  void WriteHand(const std::array<double, 23>& sample) const noexcept;

  /// ROS 会话报文，kind 3 为已发布目标，4 为收到的反馈。载荷为原始 CDR。
  void WriteSession(std::uint64_t kind, const void* data, std::size_t bytes) const noexcept;

  /// 采集或序列化失败也要占用一个序号，便于接收端核实丢包。
  void Missed() const noexcept {
    if (session_) sequence_.fetch_add(1, std::memory_order_relaxed);
  }

  /** @brief 发出一帧带类型和单调时间戳的数值样本。
   * @param[in] values 与 record_vr.py 对应的本机双精度字段。
   */
  void Write(const std::initializer_list<double>& values) const;

  /** @brief 将同一次 SDK 回调的关节及末端反馈作为一个完整报文发送。
   * @param[in] values 预分配的观测数组，按模型中的关节和末端顺序填充。
   */
  void Write(const std::vector<double>& values) const;

  /** @brief 发送模型布局，接收端据此解释手柄、臂和关节下标。
   * @param[in] layout 不含通信凭据的 JSON 对象。
   */
  void WriteLayout(const std::string& layout) const;

 private:
  /// @brief 本地套接字，负值表示未启用。
  int fd_{-1};
  bool session_{false};
  mutable std::atomic<std::uint64_t> sequence_{0};
};

// Optional VM diagnostics. Begin through Finish run only on the control
// thread. The writer never owns a lock or a reference to control state.
class ControlStats {
 public:
  ControlStats() noexcept;
  ~ControlStats();
  ControlStats(const ControlStats&) = delete;
  ControlStats& operator=(const ControlStats&) = delete;

  void Begin() const noexcept;
  void Awake() const noexcept;
  void Ticked() const noexcept;
  void Finish(std::chrono::steady_clock::time_point input, bool braking,
              bool homing, int error, bool snapshot_skipped) noexcept;

  enum Step { feedback, publish, record };
  class Span {
   public:
    explicit Span(Step step) noexcept;
    ~Span();
    Span(const Span&) = delete;
    Span& operator=(const Span&) = delete;
   private:
    Step step_;
    long long started_;
  };

 private:
  int sender_ = -1;
  unsigned dropped_ = 0;
  std::thread writer_;
};
}  // namespace modi_vr_teleop
#endif
