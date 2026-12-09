/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#include "server/http_server.h"

#include <arpa/inet.h>
#include <fcntl.h>
#include <netinet/in.h>
#include <netinet/tcp.h>
#include <sys/socket.h>
#include <unistd.h>

#include <cstring>
#include <fstream>
#include <sstream>

#include "common/logger.h"

namespace deepway {
namespace simulator {

namespace {
constexpr int kListenBacklog = 16;
constexpr size_t kMaxRequestSize = 1 << 20;  // 1MB，命令体远小于此
constexpr int kRecvTimeoutSec = 5;

std::string ContentTypeOf(const std::string& path) {
  auto ends_with = [&path](const char* suffix) {
    const size_t n = std::strlen(suffix);
    return path.size() >= n && path.compare(path.size() - n, n, suffix) == 0;
  };
  if (ends_with(".html")) return "text/html; charset=utf-8";
  if (ends_with(".js"))   return "application/javascript; charset=utf-8";
  if (ends_with(".css"))  return "text/css; charset=utf-8";
  if (ends_with(".json")) return "application/json";
  if (ends_with(".svg"))  return "image/svg+xml";
  return "text/plain; charset=utf-8";
}

// 拒绝 .. 与绝对路径，防止读到 web_root 之外
bool IsSafeRelativePath(const std::string& path) {
  if (path.empty() || path.front() == '/') {
    return false;
  }
  return path.find("..") == std::string::npos;
}

bool SendAll(int fd, const char* data, size_t size) {
  size_t sent = 0;
  while (sent < size) {
    const ssize_t n = ::send(fd, data + sent, size - sent, MSG_NOSIGNAL);
    if (n <= 0) {
      return false;
    }
    sent += static_cast<size_t>(n);
  }
  return true;
}
}  // namespace

HttpServer::~HttpServer() { Stop(); }

bool HttpServer::Start(int port, const std::string& web_root,
                       Handler handler) {
  if (running_) {
    return true;
  }
  port_ = port;
  web_root_ = web_root;
  handler_ = std::move(handler);

  listen_fd_ = ::socket(AF_INET, SOCK_STREAM, 0);
  if (listen_fd_ < 0) {
    AERROR << "http server: create socket failed: " << std::strerror(errno);
    return false;
  }
  int opt = 1;
  ::setsockopt(listen_fd_, SOL_SOCKET, SO_REUSEADDR, &opt, sizeof(opt));

  sockaddr_in addr{};
  addr.sin_family = AF_INET;
  addr.sin_addr.s_addr = htonl(INADDR_ANY);
  addr.sin_port = htons(static_cast<uint16_t>(port));
  if (::bind(listen_fd_, reinterpret_cast<sockaddr*>(&addr), sizeof(addr)) < 0) {
    AERROR << "http server: bind port " << port
           << " failed: " << std::strerror(errno);
    ::close(listen_fd_);
    listen_fd_ = -1;
    return false;
  }
  if (::listen(listen_fd_, kListenBacklog) < 0) {
    AERROR << "http server: listen failed: " << std::strerror(errno);
    ::close(listen_fd_);
    listen_fd_ = -1;
    return false;
  }

  running_ = true;
  thread_ = std::thread(&HttpServer::AcceptLoop, this);
  AINFO << "http server listening on port " << port << ", web root "
        << web_root_;
  return true;
}

void HttpServer::Stop() {
  if (!running_.exchange(false)) {
    return;
  }
  if (listen_fd_ >= 0) {
    // shutdown 让阻塞中的 accept 立即返回
    ::shutdown(listen_fd_, SHUT_RDWR);
    ::close(listen_fd_);
    listen_fd_ = -1;
  }
  if (thread_.joinable()) {
    thread_.join();
  }
}

void HttpServer::AcceptLoop() {
  while (running_) {
    const int fd = ::accept(listen_fd_, nullptr, nullptr);
    if (fd < 0) {
      if (!running_) {
        break;
      }
      continue;
    }
    timeval tv{kRecvTimeoutSec, 0};
    ::setsockopt(fd, SOL_SOCKET, SO_RCVTIMEO, &tv, sizeof(tv));
    ::setsockopt(fd, SOL_SOCKET, SO_SNDTIMEO, &tv, sizeof(tv));
    // 每连接一个线程：浏览器会并发多条连接，顺序处理会互相阻塞
    std::thread(&HttpServer::HandleConnection, this, fd).detach();
  }
}

void HttpServer::HandleConnection(int fd) {
  std::string raw;
  char buffer[8192];
  size_t header_end = std::string::npos;

  // 先读到请求头结束
  while (raw.size() < kMaxRequestSize) {
    const ssize_t n = ::recv(fd, buffer, sizeof(buffer), 0);
    if (n <= 0) {
      break;
    }
    raw.append(buffer, static_cast<size_t>(n));
    header_end = raw.find("\r\n\r\n");
    if (header_end != std::string::npos) {
      break;
    }
  }
  if (header_end == std::string::npos) {
    ::close(fd);
    return;
  }
  auto reject = [fd](int status, const std::string& message) {
    const std::string head = "HTTP/1.1 " + std::to_string(status) +
        " ERROR\r\nContent-Type: text/plain; charset=utf-8\r\nContent-Length: " +
        std::to_string(message.size()) + "\r\nConnection: close\r\n\r\n";
    SendAll(fd, head.data(), head.size());
    SendAll(fd, message.data(), message.size());
    ::close(fd);
  };

  HttpRequest request;
  {
    std::istringstream header_stream(raw.substr(0, header_end));
    std::string line;
    std::getline(header_stream, line);
    std::istringstream request_line(line);
    std::string version;
    request_line >> request.method >> request.path >> version;
  }

  // 有 body 就按 Content-Length 补齐
  size_t content_length = 0;
  {
    const std::string headers = raw.substr(0, header_end);
    std::string lower = headers;
    for (auto& c : lower) {
      c = static_cast<char>(::tolower(c));
    }
    const size_t pos = lower.find("content-length:");
    if (pos != std::string::npos) {
      content_length = static_cast<size_t>(
          std::strtoul(headers.c_str() + pos + std::strlen("content-length:"),
                       nullptr, 10));
    }
  }
  const size_t body_begin = header_end + 4;
  // 场景库是整文件覆盖：正文未收齐时绝不能将合法的 protobuf 前缀交给保存器。
  if (body_begin > kMaxRequestSize ||
      content_length > kMaxRequestSize - body_begin) {
    reject(413, "request exceeds 1 MiB limit; file unchanged");
    return;
  }
  while (raw.size() - body_begin < content_length &&
         raw.size() < kMaxRequestSize) {
    const ssize_t n = ::recv(fd, buffer, sizeof(buffer), 0);
    if (n <= 0) {
      break;
    }
    raw.append(buffer, static_cast<size_t>(n));
  }
  if (raw.size() - body_begin < content_length) {
    reject(400, "incomplete request body; file unchanged");
    return;
  }
  request.body = raw.substr(body_begin, content_length);

  // 去掉 query string
  const size_t query = request.path.find('?');
  if (query != std::string::npos) {
    request.path = request.path.substr(0, query);
  }

  HttpResponse response;
  bool handled = false;
  if (handler_) {
    handled = handler_(request, &response);
  }
  if (!handled && request.method == "GET") {
    handled = ServeStatic(request.path, &response);
  }
  if (!handled) {
    response.status = 404;
    response.content_type = "text/plain; charset=utf-8";
    response.body = "not found: " + request.path;
  }

  std::ostringstream out;
  out << "HTTP/1.1 " << response.status
      << (response.status == 200 ? " OK" : " ERROR") << "\r\n"
      << "Content-Type: " << response.content_type << "\r\n"
      << "Content-Length: " << response.body.size() << "\r\n"
      << "Cache-Control: no-store\r\n"
      << "Connection: close\r\n\r\n";
  const std::string head = out.str();
  if (SendAll(fd, head.data(), head.size())) {
    SendAll(fd, response.body.data(), response.body.size());
  }
  ::close(fd);
}

bool HttpServer::ServeStatic(const std::string& path,
                             HttpResponse* response) const {
  std::string relative = (path == "/" || path.empty()) ? "index.html"
                                                       : path.substr(1);
  if (!IsSafeRelativePath(relative)) {
    return false;
  }
  const std::string full = web_root_ + "/" + relative;
  std::ifstream file(full, std::ios::binary);
  if (!file.is_open()) {
    return false;
  }
  std::ostringstream content;
  content << file.rdbuf();
  response->status = 200;
  response->content_type = ContentTypeOf(relative);
  response->body = content.str();
  return true;
}

}  // namespace simulator
}  // namespace deepway
