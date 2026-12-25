#include "communication/lan_access.hpp"

#include <openssl/crypto.h>
#include <openssl/rand.h>

#include <boost/beast/websocket/rfc6455.hpp>
#include <fstream>
#include <iostream>
#include <sstream>
#include <stdexcept>

namespace modi_vr_teleop {
namespace http = boost::beast::http;
LanAccess::LanAccess(const std::string& host, const int& port,
                     const std::string& directory, const std::string& root)
    : authority_(port == 443 ? host : host + ":" + std::to_string(port)) {
  if (!SSL_CTX_set_min_proto_version(context_.native_handle(), TLS1_2_VERSION))
    throw std::runtime_error("无法设置 TLS 最低版本");
  context_.use_certificate_chain_file(directory + "/cert.pem");
  context_.use_private_key_file(directory + "/key.pem",
                                boost::asio::ssl::context::pem);
  if (!SSL_CTX_check_private_key(context_.native_handle()))
    throw std::runtime_error("局域网服务证书与私钥不匹配");
  std::ifstream page(root + "/pair.html");
  page_.assign(std::istreambuf_iterator<char>(page), {});
  if (page_.empty()) throw std::runtime_error("缺少头显配对页面");
  std::ifstream file(directory + "/token");
  std::string token;
  if (!(file >> token) || token.size() != 64 ||
      token.find_first_not_of("0123456789abcdef") != std::string::npos)
    throw std::runtime_error("局域网配对凭据无效");
  cookie_ = "__Host-modi=" + token;
  unsigned int random = 0;
  if (RAND_bytes(reinterpret_cast<unsigned char*>(&random), sizeof(random)) !=
      1)
    throw std::runtime_error("无法生成配对码");
  pin_ = std::to_string(100000000U + random % 100000000U).substr(1);
  std::cout << "Quest 局域网地址 https://" << authority_ << "/  本次配对码 "
            << pin_ << std::endl;
}

boost::asio::ssl::context& LanAccess::context() { return context_; }

bool LanAccess::Authorize(const http::request<http::string_body>& request,
                          const bool& local,
                          http::response<http::string_body>& response) {
  const auto path = request.target().substr(0, request.target().find('?'));
  const bool upgrade = boost::beast::websocket::is_upgrade(request);
  const bool pairing = request.method() == http::verb::post && path == "/pair";
  const auto origin = request[http::field::origin];
  response.result(http::status::forbidden);
  response.set("X-Frame-Options", "DENY");
  response.set("Referrer-Policy", "same-origin");
  if (request.count(http::field::host) != 1 ||
      request[http::field::host] != authority_ ||
      request.count(http::field::origin) > 1 ||
      ((upgrade || pairing || !origin.empty()) &&
       origin != "https://" + authority_))
    return false;

  if (pairing) {
    const auto now = std::chrono::steady_clock::now();
    const auto& body = request.body();
    const bool limited = now < next_attempt_;
    if (!limited) {
      next_attempt_ = now + std::chrono::seconds(1);
      if (body.size() == pin_.size() + 4 && body.compare(0, 4, "pin=") == 0 &&
          CRYPTO_memcmp(body.data() + 4, pin_.data(), pin_.size()) == 0) {
        response.result(http::status::see_other);
        response.set(http::field::location, "/");
        response.set(
            http::field::set_cookie,
            cookie_ +
                "; Path=/; Secure; HttpOnly; SameSite=Strict; Max-Age=2592000");
        return false;
      }
    }
    response.result(limited ? http::status::too_many_requests
                            : http::status::forbidden);
    response.set(http::field::content_type, "text/html; charset=utf-8");
    response.body() = page_;
    const auto pos = response.body().find("<!-- error -->");
    if (pos != std::string::npos)
      response.body().replace(
          pos, 14, limited ? "请稍等一秒再试" : "配对码有误，请核对启动终端");
    return false;
  }
  if (request.method() != http::verb::get) return false;
  if (path == "/health") {
    if (!local || upgrade) return false;
    response.result(http::status::ok);
    return true;
  }

  std::istringstream fields(std::string{request[http::field::cookie]});
  std::string value;
  while (std::getline(fields >> std::ws, value, ';')) {
    if (value.size() == cookie_.size() &&
        CRYPTO_memcmp(value.data(), cookie_.data(), cookie_.size()) == 0) {
      response.result(http::status::ok);
      return true;
    }
  }
  if (!upgrade && (path == "/" || path == "/index.html")) {
    response.result(http::status::ok);
    response.set(http::field::content_type, "text/html; charset=utf-8");
    response.body() = page_;
  }
  return false;
}
}  // namespace modi_vr_teleop
