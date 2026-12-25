/**
 * @class modi_vr_teleop::LanAccess
 * @brief 管理局域网证书、浏览器配对和请求来源校验。
 * @details 由 WebSocketServer 持有。每次启动签发新配对码，已配对的浏览器
 * 通过持久化的随机凭据重连。凭据只经加密连接中的 HttpOnly Cookie 传输。
 * @par 线程约束
 * 在启动监听前构造，运行期间仅网络线程访问。
 */
#ifndef MODI_VR_TELEOP_COMMUNICATION_LAN_ACCESS_HPP_
#define MODI_VR_TELEOP_COMMUNICATION_LAN_ACCESS_HPP_

#include <boost/asio/ssl.hpp>
#include <boost/beast/http.hpp>
#include <chrono>
#include <string>

namespace modi_vr_teleop {
class LanAccess {
 public:
  /**
   * @brief 加载当前监听地址的证书、私钥及配对凭据。
   * @param[in] host 监听的 IPv4 地址。
   * @param[in] port HTTPS 端口。
   * @param[in] directory 受保护的本地凭据目录。
   * @param[in] root 安装后的网页目录。
   */
  LanAccess(const std::string& host, const int& port,
            const std::string& directory, const std::string& root);

  /**
   * @brief 提供服务端握手配置。
   * @return 生命周期与本对象一致的 TLS 上下文。
   */
  boost::asio::ssl::context& context();

  /**
   * @brief 核对来源及凭据，未配对时处理登录页面和配对提交。
   * @param[in] request 解密后的请求。
   * @param[in] local 请求是否来自监听地址本机。
   * @param[in,out] response 拒绝或完成配对时写入的响应。
   * @return 允许后续处理网页、健康检查或 WebSocket 升级时返回 true。
   */
  bool Authorize(
      const boost::beast::http::request<boost::beast::http::string_body>&
          request,
      const bool& local,
      boost::beast::http::response<boost::beast::http::string_body>& response);

 private:
  /// @brief 服务端 TLS 配置。
  boost::asio::ssl::context context_{boost::asio::ssl::context::tls_server};

  /// @brief 浏览器应当发送的 Host 字段。
  std::string authority_;

  /// @brief 首次连接时显示的配对页面。
  std::string page_;

  /// @brief 本次启动有效的数字配对码。
  std::string pin_;

  /// @brief 可信浏览器携带的完整 Cookie 键值对。
  std::string cookie_;

  /// @brief 下一次允许校验配对码的单调时刻。
  std::chrono::steady_clock::time_point next_attempt_{};
};
}  // namespace modi_vr_teleop
#endif
