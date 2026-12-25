#include "communication/teleop_trace.hpp"

#include <sys/socket.h>
#include <sys/stat.h>
#include <sys/un.h>
#include <unistd.h>

#include <chrono>
#include <cstdio>
#include <cstdlib>
#include <cstring>

namespace modi_vr_teleop {
TeleopTrace::TeleopTrace(Source source) noexcept {
  const char* path = std::getenv("VR_TELEOP_SESSION_SOCKET");
  // SDK 的原始数据不属于 ROS 会话。两种录制器都不能收到对方的报文。
  if ((path && source == Source::sdk) || (!path && source == Source::ros)) return;
  sockaddr_un address{};
  address.sun_family = AF_UNIX;
  if (path) {
    if (path[0] != '/' || std::strlen(path) >= sizeof(address.sun_path)) return;
    std::strcpy(address.sun_path, path);
  } else {
    std::snprintf(address.sun_path, sizeof(address.sun_path),
                  "/tmp/modi-vr-%u/sdk-trace.sock",
                  static_cast<unsigned>(getuid()));
  }
  struct stat file {};
  if (lstat(address.sun_path, &file) != 0 || !S_ISSOCK(file.st_mode) ||
      file.st_uid != getuid())
    return;
  fd_ = socket(AF_UNIX, SOCK_SEQPACKET | SOCK_CLOEXEC | SOCK_NONBLOCK, 0);
  if (fd_ < 0) return;
  // 再检查实际连接到的对端，避免路径在 lstat 后被替换。
  ucred peer{};
  socklen_t length = sizeof(peer);
  if (connect(fd_, reinterpret_cast<sockaddr*>(&address), sizeof(address)) ||
      (path && (getsockopt(fd_, SOL_SOCKET, SO_PEERCRED, &peer, &length) ||
                length != sizeof(peer) || peer.uid != getuid()))) {
    close(fd_);
    fd_ = -1;
    return;
  }
  session_ = path != nullptr;
}

TeleopTrace::~TeleopTrace() {
  if (fd_ < 0) return;
  WriteSession(0, nullptr, 0);
  close(fd_);
}

void TeleopTrace::WriteSession(std::uint64_t kind, const void* data,
                               std::size_t bytes) const noexcept {
  if (!session_) return;
  using namespace std::chrono;
  // Linux x86_64 / aarch64 小端 <QQQQ>。同一连接内的并发写可乱序，
  // 每次尝试先占一个序号，结束包序号可核对总数。不等待、不重发。
  std::uint64_t header[]{
      kind, sequence_.fetch_add(1, std::memory_order_relaxed) + 1,
      static_cast<std::uint64_t>(
          duration_cast<nanoseconds>(system_clock::now().time_since_epoch()).count()),
      static_cast<std::uint64_t>(
          duration_cast<nanoseconds>(steady_clock::now().time_since_epoch()).count())};
  iovec parts[]{{header, sizeof(header)}, {const_cast<void*>(data), bytes}};
  msghdr msg{};
  msg.msg_iov = parts;
  msg.msg_iovlen = bytes ? 2 : 1;
  (void)sendmsg(fd_, &msg, MSG_DONTWAIT | MSG_NOSIGNAL);
}

void TeleopTrace::WriteHand(const std::array<double, 23>& sample) const noexcept {
  if (session_) {
    WriteSession(2, sample.data(), sample.size() * sizeof(double));
  } else if (enabled()) {
    (void)send(fd_, sample.data(), 17 * sizeof(double), MSG_DONTWAIT | MSG_NOSIGNAL);
  }
}

void TeleopTrace::Write(const std::initializer_list<double>& values) const {
  if (enabled())
    (void)send(fd_, values.begin(), values.size() * sizeof(double),
               MSG_DONTWAIT | MSG_NOSIGNAL);
}

void TeleopTrace::Write(const std::vector<double>& values) const {
  if (enabled())
    (void)send(fd_, values.data(), values.size() * sizeof(double),
               MSG_DONTWAIT | MSG_NOSIGNAL);
}

void TeleopTrace::WriteLayout(const std::string& layout) const {
  if (session_)
    WriteSession(1, layout.data(), layout.size());
  else if (enabled())
    (void)send(fd_, layout.data(), layout.size(), MSG_DONTWAIT | MSG_NOSIGNAL);
}
}  // namespace modi_vr_teleop

// Keep Linux's TCP_INFO definition separate from Boost.Asio's netinet/tcp.h.
#include "communication/wss_stats.hpp"

#include <fcntl.h>
#include <linux/tcp.h>
#include <netinet/in.h>
#include <sys/ioctl.h>
#include <sys/resource.h>

#include <cerrno>

namespace modi_vr_teleop {
namespace {
struct WssSample {
  long long steady, gap;
  unsigned connection, dropped;
  double client_gap;
  long long rtt = -1, unacked = -1, retrans = -1, ooo = -1;
  int receive_queue = -1, send_queue = -1;
};

void WriteWssStats(int reader, int log) noexcept {
  auto* file = fdopen(log, "w");
  if (file) {
    // All socket metrics are observed on the server. Retransmissions count
    // outgoing data only. Inbound out-of-order packets are not a loss count.
    std::fprintf(file, "vm_steady_ns,connection,xr_recv_gap_ns,xr_client_gap_ms,"
                       "server_srtt_us,server_unacked,server_tx_retrans_total,"
                       "server_rx_ooo_total,server_rx_queue_bytes,"
                       "server_tx_queue_bytes,stats_dropped_total\n");
    WssSample row{};
    while (true) {
      const auto n = recv(reader, &row, sizeof(row), 0);
      if (n < 0 && errno == EINTR) continue;
      if (n != sizeof(row)) break;
      if (std::fprintf(file, "%lld,%u,%lld,%.3f,%lld,%lld,%lld,%lld,%d,%d,%u\n",
                       row.steady, row.connection, row.gap, row.client_gap,
                       row.rtt, row.unacked, row.retrans, row.ooo,
                       row.receive_queue, row.send_queue, row.dropped) < 0 ||
          std::fflush(file) != 0)
        break;
    }
    std::fclose(file);
  } else {
    close(log);
  }
  close(reader);
}
// Both sidecars use their own bounded queue. Only the consumer formats and
// writes CSV. If the writer stalls, the producer drops diagnostics, never work.
int OpenStats(const char* prefix, std::thread& writer,
              void (*consume)(int, int)) noexcept {
  const char* path = std::getenv("VR_TELEOP_SESSION_SOCKET");
  struct stat info {};
  if (!path || *path != '/' || lstat(path, &info) || !S_ISSOCK(info.st_mode) ||
      info.st_uid != getuid())
    return -1;
  char name[512];
  const auto dir = std::strrchr(path, '/') - path;
  if (dir <= 0 || dir > 400) return -1;
  const auto started = std::chrono::duration_cast<std::chrono::nanoseconds>(
      std::chrono::system_clock::now().time_since_epoch()).count();
  std::snprintf(name, sizeof(name), "%.*s/%s-%lld-%d.csv",
                static_cast<int>(dir), path, prefix, static_cast<long long>(started), getpid());
  int pair[2];
  if (socketpair(AF_UNIX, SOCK_SEQPACKET | SOCK_CLOEXEC, 0, pair)) return -1;
  const int log = open(name, O_WRONLY | O_CREAT | O_EXCL | O_NOFOLLOW | O_CLOEXEC, 0600);
  if (log >= 0) {
    try {
      writer = std::thread(consume, pair[1], log);
      return pair[0];
    } catch (...) {
      close(log);
    }
  }
  close(pair[0]);
  close(pair[1]);
  return -1;
}

long long SteadyNs() noexcept {
  return std::chrono::duration_cast<std::chrono::nanoseconds>(
      std::chrono::steady_clock::now().time_since_epoch()).count();
}

struct Cycle {
  long long begin, awake, ticked, end, input;
  long long ns[3];
  long long cpu_us;
  long voluntary, involuntary;
  int error;
  unsigned publications, dropped;
  bool braking, homing, skipped;
};
// The ROS driver is called synchronously by Tick. No lock or shared mutable
// state between executors, and no timings outside an instrumented cycle.
thread_local Cycle cycle{};

void WriteControlStats(int reader, int log) noexcept {
  auto* file = fdopen(log, "w");
  if (file) {
    // feedback / publish / record are subsets of Tick. CPU and context
    // switches are cumulative for this thread, including deliberately sleeping.
    std::fprintf(file, "vm_steady_ns,wait_ns,tick_ns,feedback_ns,publish_ns,"
                       "record_ns,post_tick_ns,frame_steady_ns,publishes,"
                       "braking,homing,error,snapshot_skipped,thread_cpu_us,"
                       "voluntary_switches,involuntary_switches,stats_dropped_total\n");
    Cycle r{};
    unsigned rows = 0;
    for (;;) {
      const auto n = recv(reader, &r, sizeof(r), 0);
      if (n < 0 && errno == EINTR) continue;
      if (n != sizeof(r)) break;
      if (std::fprintf(file, "%lld,%lld,%lld,%lld,%lld,%lld,%lld,%lld,%u,"
                             "%d,%d,%d,%d,%lld,%ld,%ld,%u\n",
                       r.begin, r.awake - r.begin, r.ticked - r.awake,
                       r.ns[0], r.ns[1], r.ns[2], r.end - r.ticked, r.input,
                       r.publications, r.braking, r.homing, r.error, r.skipped,
                       r.cpu_us, r.voluntary, r.involuntary, r.dropped) < 0 ||
          (++rows % 100 == 0 && std::fflush(file) != 0)) break;
    }
    std::fclose(file);
  } else {
    close(log);
  }
  close(reader);
}
}  // namespace

ControlStats::ControlStats() noexcept {
  sender_ = OpenStats("control", writer_, WriteControlStats);
}

ControlStats::~ControlStats() {
  if (sender_ >= 0) close(sender_);
  if (writer_.joinable()) writer_.join();
}

void ControlStats::Begin() const noexcept {
  if (sender_ < 0) return;
  cycle = {};
  cycle.begin = SteadyNs();
}

void ControlStats::Awake() const noexcept {
  if (sender_ >= 0) cycle.awake = SteadyNs();
}

void ControlStats::Ticked() const noexcept {
  if (sender_ >= 0) cycle.ticked = SteadyNs();
}

ControlStats::Span::Span(Step step) noexcept
    : step_(step), started_(cycle.begin ? SteadyNs() : 0) {}

ControlStats::Span::~Span() {
  if (!started_) return;
  cycle.ns[step_] += SteadyNs() - started_;
  if (step_ == publish) ++cycle.publications;
}

void ControlStats::Finish(std::chrono::steady_clock::time_point input, bool braking,
                          bool homing, int error, bool snapshot_skipped) noexcept {
  if (sender_ < 0) return;
  cycle.end = SteadyNs();
  cycle.input = std::chrono::duration_cast<std::chrono::nanoseconds>(
      input.time_since_epoch()).count();
  cycle.braking = braking;
  cycle.homing = homing;
  cycle.error = error;
  cycle.skipped = snapshot_skipped;
  cycle.dropped = dropped_;
  rusage usage{};
  if (getrusage(RUSAGE_THREAD, &usage) == 0) {
    cycle.cpu_us = (usage.ru_utime.tv_sec + usage.ru_stime.tv_sec) * 1000000LL +
                   usage.ru_utime.tv_usec + usage.ru_stime.tv_usec;
    cycle.voluntary = usage.ru_nvcsw;
    cycle.involuntary = usage.ru_nivcsw;
  } else {
    cycle.cpu_us = cycle.voluntary = cycle.involuntary = -1;
  }
  if (send(sender_, &cycle, sizeof(cycle), MSG_DONTWAIT | MSG_NOSIGNAL) < 0)
    ++dropped_;
  cycle.begin = 0;
}

WssStats::WssStats() noexcept {
  sender_ = OpenStats("wss", writer_, WriteWssStats);
}

WssStats::~WssStats() {
  if (sender_ >= 0) close(sender_);
  if (writer_.joinable()) writer_.join();
}

void WssStats::Observe(int socket, std::chrono::steady_clock::time_point received,
                       double client_ms) noexcept {
  if (sender_ < 0) return;
  const auto now = std::chrono::duration_cast<std::chrono::nanoseconds>(
      received.time_since_epoch()).count();
  const auto gap = last_ ? now - last_ : 0;
  const auto dt = last_ ? client_ms - client_ms_ : 0.;
  last_ = now;
  client_ms_ = client_ms;
  // 20 Hz normally, plus the first XR sample after any 25 ms gap.
  if (sampled_ && now - sampled_ < 50000000 && gap < 25000000 && dt < 25.) return;
  sampled_ = now;
  WssSample row{now, gap, connection_, dropped_, dt};
  tcp_info tcp{};
  socklen_t length = sizeof(tcp);
  if (!getsockopt(socket, IPPROTO_TCP, TCP_INFO, &tcp, &length)) {
    row.rtt = tcp.tcpi_rtt;
    row.unacked = tcp.tcpi_unacked;
    row.retrans = tcp.tcpi_total_retrans;
    if (length >= offsetof(tcp_info, tcpi_rcv_ooopack) + sizeof(tcp.tcpi_rcv_ooopack))
      row.ooo = tcp.tcpi_rcv_ooopack;
  }
  (void)ioctl(socket, FIONREAD, &row.receive_queue);
  (void)ioctl(socket, TIOCOUTQ, &row.send_queue);
  if (send(sender_, &row, sizeof(row), MSG_DONTWAIT | MSG_NOSIGNAL) < 0)
    ++dropped_;
}
}  // namespace modi_vr_teleop
