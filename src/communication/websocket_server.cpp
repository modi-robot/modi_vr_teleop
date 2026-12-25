#include "communication/websocket_server.hpp"

#include <unistd.h>
#ifdef __linux__
#include <netinet/tcp.h>
#endif

#include <boost/beast/ssl.hpp>
#include <fstream>
#include <stdexcept>
#include <type_traits>

#include "communication/lan_access.hpp"
namespace modi_vr_teleop {
namespace net = boost::asio;
namespace beast = boost::beast;
namespace http = beast::http;
namespace ws = beast::websocket;
using tcp = net::ip::tcp;
WebSocketServer::WebSocketServer(
    const std::string& host, const int& port, const std::string& root,
    const std::function<void(const QuestFrame&)>& submit,
    const std::string& lan_directory)
    : submit_(submit) {
  const auto address = net::ip::make_address_v4(host);
  if (port < 1 || port > 65535 || address.is_unspecified() ||
      address.is_multicast())
    throw std::invalid_argument("请指定有效的本机 IPv4 地址和端口");
  if (lan_directory.empty() && host != "127.0.0.1")
    throw std::invalid_argument("非回环服务必须使用局域网 TLS 配置");
  std::ifstream page(root + "/index.html"), script(root + "/client.js");
  if (!page || !script) throw std::runtime_error("头显网页未安装 " + root);
  page_.assign(std::istreambuf_iterator<char>(page), {});
  script_.assign(std::istreambuf_iterator<char>(script), {});
  acceptor_.open(tcp::v4());
  acceptor_.set_option(tcp::acceptor::reuse_address(true));
  acceptor_.bind({address, static_cast<unsigned short>(port)});
  if (!lan_directory.empty())
    lan_ = std::make_unique<LanAccess>(host, port, lan_directory, root);
  acceptor_.listen();
  acceptor_.async_accept(
      [this](const beast::error_code& result, tcp::socket peer) {
        OnAccept(result, std::move(peer));
      });
  worker_ = std::thread([this] { io_.run(); });
}

WebSocketServer::~WebSocketServer() {
  io_.stop();
  if (worker_.joinable()) worker_.join();
}

void WebSocketServer::Publish(const Json::Value& state) {
  std::lock_guard<std::mutex> lock(mutex_);
  state_ = state;
  ++revision_;
}

void WebSocketServer::OnAccept(const beast::error_code& ec,
                               tcp::socket client) {
  if (io_.stopped()) return;
  acceptor_.async_accept(
      [this](const beast::error_code& result, tcp::socket peer) {
        OnAccept(result, std::move(peer));
      });
  if (ec) return;
  beast::error_code option_error;
  client.set_option(tcp::no_delay(true), option_error);
  beast::tcp_stream stream(std::move(client));
  stream.expires_after(std::chrono::seconds(5));
  if (lan_) {
    auto connection =
        std::make_shared<ws::stream<beast::ssl_stream<beast::tcp_stream>>>(
            std::move(stream), lan_->context());
    connection->next_layer().async_handshake(
        net::ssl::stream_base::server,
        [this, connection](beast::error_code result) {
          if (!result) OnConnected(connection);
        });
  } else {
    OnConnected(
        std::make_shared<ws::stream<beast::tcp_stream>>(std::move(stream)));
  }
}

template <typename Connection>
void WebSocketServer::OnConnected(
    const std::shared_ptr<Connection>& connection) {
  auto buffer = std::make_shared<beast::flat_buffer>();
  auto parser = std::make_shared<http::request_parser<http::string_body>>();
  parser->body_limit(256);
  http::async_read(
      connection->next_layer(), *buffer, *parser,
      [this, connection, buffer, parser](beast::error_code error, std::size_t) {
        if (error) return;
        auto& stream = beast::get_lowest_layer(*connection);
        const auto peer = stream.socket().remote_endpoint(error);
        if (error) return;
        const auto listener = acceptor_.local_endpoint();
        const auto& req = parser->get();
        const auto path = req.target().substr(0, req.target().find('?'));
        const auto port = std::to_string(listener.port());
        const auto host = std::string(req[http::field::host]);
        const auto origin = std::string(req[http::field::origin]);
        auto response = std::make_shared<http::response<http::string_body>>(
            http::status::ok, 11);
        response->set(http::field::cache_control, "no-store");
        bool allowed;
        if (lan_) {
          allowed = lan_->Authorize(req, peer.address() == listener.address(),
                                    *response);
        } else {
          allowed =
              req.method() == http::verb::get &&
              (host == "localhost:" + port || host == "127.0.0.1:" + port) &&
              (origin.empty() || origin == "http://" + host);
          if (!allowed) response->result(http::status::forbidden);
        }
        if (allowed) {
          if (path == "/ws" && ws::is_upgrade(req)) {
            if (active_.expired()) {
              active_ = connection;
              // Only the bundled UI opts in. Replay tools and older clients
              // still receive a response to each incoming request.
              compact_ = req.target() == "/ws?ui=1";
              stream.expires_never();
              auto options =
                  ws::stream_base::timeout::suggested(beast::role_type::server);
              options.idle_timeout = std::chrono::seconds(5);
              options.handshake_timeout = std::chrono::seconds(3);
              connection->set_option(options);
              connection->read_message_max(32768);
              connection->async_accept(req, [this, connection,
                                             parser](beast::error_code err) {
                if (err) return;
                writing_ = closed_ = false;
                last_reply_ = 0;
                stats_.Connected();
                pending_.reset();
                buffer_.consume(buffer_.size());
                connection->async_read(
                    buffer_, [this, connection](const beast::error_code& result,
                                                std::size_t size) {
                      OnReceive(connection, result, size);
                    });
              });
              return;
            }
            response->result(http::status::conflict);
          } else if (path == "/" || path == "/index.html") {
            response->set(http::field::content_type,
                          "text/html; charset=utf-8");
            response->body() = page_;
          } else if (path == "/static/client.js") {
            response->set(http::field::content_type,
                          "application/javascript; charset=utf-8");
            response->body() = script_;
          } else if (path == "/health") {
            response->body() = std::to_string(::getpid());
          } else
            response->result(http::status::not_found);
        }
        response->keep_alive(false);
        response->prepare_payload();
        http::async_write(
            connection->next_layer(), *response,
            [connection, response](beast::error_code ec, std::size_t) {
              if constexpr (!std::is_same_v<Connection,
                                            ws::stream<beast::tcp_stream>>) {
                if (!ec)
                  connection->next_layer().async_shutdown(
                      [connection](beast::error_code) {});
              }
            });
      });
}

template <typename Connection>
void WebSocketServer::OnReceive(const std::shared_ptr<Connection>& connection,
                                const beast::error_code& error,
                                const std::size_t& bytes) {
  if (closed_) return;
  if (error || !bytes || !connection->got_text()) {
    Disconnect(connection);
    return;
  }
  QuestFrame frame;
  double timestamp = 0;
  const bool motion = QuestProtocol::Decode(
      beast::buffers_to_string(buffer_.data()), frame, timestamp);
  buffer_.consume(buffer_.size());
  // Never throttle input or wait for a write. Release, stop, tracking
  // loss and button edges must always reach the controller in order.
  if (motion) submit_(frame);
  connection->async_read(
      buffer_, [this, connection](const beast::error_code& result, std::size_t size) {
        OnReceive(connection, result, size);
      });
  if (motion && frame.client_time_ms > 0.)
    stats_.Observe(beast::get_lowest_layer(*connection).socket().native_handle(),
                   frame.stamp, frame.client_time_ms);
  Json::Value reply;
  {
    std::lock_guard<std::mutex> lock(mutex_);
    // UI state is published at 50 Hz. Reply to all pings and stop frames,
    // even if the latest state has not changed since the previous XR frame.
    if (compact_ && motion && !frame.hands.empty() && last_reply_ == revision_) {
#ifdef TCP_QUICKACK
      // Skipping a redundant UI reply also removes its piggybacked ACK.
      // Request an immediate TCP ACK on Linux without waiting for new state.
      const int enable = 1;
      const auto fd = beast::get_lowest_layer(*connection).socket().native_handle();
      (void)setsockopt(fd, IPPROTO_TCP, TCP_QUICKACK, &enable, sizeof(enable));
#endif
      return;
    }
    last_reply_ = revision_;
    reply = state_;
  }
  if (compact_) {
    // Arrays of joint positions are only consumed by non-browser clients.
    reply.removeMember("left_qpos");
    reply.removeMember("right_qpos");
  }
  reply["echo"]["t_client"] = timestamp;
  Json::StreamWriterBuilder writer;
  writer["indentation"] = "";
  auto text = std::make_shared<std::string>(Json::writeString(writer, reply));
  if (writing_) {
    pending_ = std::move(text);
  } else {
    WriteLatest(connection, std::move(text));
  }
}

template <typename Connection>
void WebSocketServer::WriteLatest(const std::shared_ptr<Connection>& connection,
                                  std::shared_ptr<std::string> text) {
  writing_ = true;
  connection->text(true);
  connection->async_write(
      net::buffer(*text),
      [this, connection, text](beast::error_code err, std::size_t) {
        writing_ = false;
        if (closed_) return;
        if (err) {
          Disconnect(connection);
          return;
        }
        if (pending_) WriteLatest(connection, std::move(pending_));
      });
}

template <typename Connection>
void WebSocketServer::Disconnect(const std::shared_ptr<Connection>& connection) {
  if (closed_) return;
  closed_ = true;
  pending_.reset();
  submit_(QuestFrame{});
  beast::error_code ignored;
  beast::get_lowest_layer(*connection).socket().close(ignored);
}
}  // namespace modi_vr_teleop
