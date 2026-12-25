/**
 * @class modi_vr_teleop::WebSocketServer
 * @brief 提供局域网加密或本机明文的头显网页和单客户端 WebSocket 服务。
 * @details 独占监听器和连接，控制状态按最新值覆盖。
 * @par 线程约束
 * 网络线程运行异步回调，控制线程更新快照，析构时等待网络线程退出。
 */
#ifndef MODI_VR_TELEOP_COMMUNICATION_WEBSOCKET_SERVER_HPP_
#define MODI_VR_TELEOP_COMMUNICATION_WEBSOCKET_SERVER_HPP_

#include <boost/asio.hpp>
#include <boost/beast.hpp>
#include <functional>
#include <mutex>
#include <thread>

#include "communication/quest_protocol.hpp"
#include "communication/wss_stats.hpp"

namespace modi_vr_teleop {
class LanAccess;
class WebSocketServer {
 public:
  /**
   * @brief 加载页面并开始监听。
   * @param[in] host 本机 IPv4 监听地址。
   * @param[in] port 本地端口。
   * @param[in] root 已安装的页面目录。
   * @param[in] submit 头显输入接收回调。
   * @param[in] lan_directory 局域网凭据目录，留空时仅允许明文回环连接。
   */
  WebSocketServer(const std::string& host, const int& port,
                  const std::string& root,
                  const std::function<void(const QuestFrame&)>& submit,
                  const std::string& lan_directory = {});

  /**
   * @brief 关闭服务并等待接收线程退出。
   */
  ~WebSocketServer();

  /**
   * @brief 替换待回传的状态。
   * @param[in] state 当前控制状态。
   */
  void Publish(const Json::Value& state);

 private:
  /**
   * @brief 处理连接接收事件并安排下一次异步接收。
   * @param[in] ec 异步接收结果。
   * @param[in] client 接收的套接字，按 Asio 回调约定移交所有权。
   */
  void OnAccept(const boost::beast::error_code& ec,
                boost::asio::ip::tcp::socket client);

  /**
   * @brief 连接就绪后读取 HTTP 请求，并在校验通过后处理升级。
   * @param[in] connection 明文连接或已完成 TLS 握手的连接。
   */
  template <typename Connection>
  void OnConnected(const std::shared_ptr<Connection>& connection);

  /**
   * @brief 处理 WebSocket 帧并回传状态。
   * @param[in] connection 当前唯一的控制连接。
   * @param[in] error 异步读取结果。
   * @param[in] bytes 帧长度。
   */
  template <typename Connection>
  void OnReceive(const std::shared_ptr<Connection>& connection,
                 const boost::beast::error_code& error,
                 const std::size_t& bytes);

  template <typename Connection>
  void WriteLatest(const std::shared_ptr<Connection>& connection,
                   std::shared_ptr<std::string> text);

  template <typename Connection>
  void Disconnect(const std::shared_ptr<Connection>& connection);

  // Only the single network executor accesses this state. active_ is held by
  // outstanding callbacks until both read and write have completed.
  bool closed_{true}, writing_{false};
  bool compact_{false};
  std::uint64_t last_reply_{0};
  WssStats stats_;
  std::shared_ptr<std::string> pending_;

  /// @brief 仅局域网模式持有 TLS 配置和配对信息。
  std::unique_ptr<LanAccess> lan_;

  /// @brief 单线程网络执行器。
  boost::asio::io_context io_;

  /// @brief 指定地址的监听器。
  boost::asio::ip::tcp::acceptor acceptor_{io_};

  /// @brief 控制连接由异步操作持有，最后一个回调结束后允许重新连接。
  std::weak_ptr<void> active_;

  /// @brief 单帧缓冲。
  boost::beast::flat_buffer buffer_;

  /// @brief 借用控制器的输入回调。
  std::function<void(const QuestFrame&)> submit_;

  /// @brief 入口页面。
  std::string page_;

  /// @brief 头显脚本。
  std::string script_;

  /// @brief 保护控制状态。
  std::mutex mutex_;

  /// @brief 控制线程写入的最新快照。
  Json::Value state_;
  std::uint64_t revision_{1};

  /// @brief 网络线程。
  std::thread worker_;
};
}  // namespace modi_vr_teleop
#endif
