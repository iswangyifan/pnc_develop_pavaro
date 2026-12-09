/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#ifndef SIMULATOR_SCENARIO_SIMULATOR_SERVER_HTTP_SERVER_H_
#define SIMULATOR_SCENARIO_SIMULATOR_SERVER_HTTP_SERVER_H_

#include <atomic>
#include <functional>
#include <string>
#include <thread>

namespace deepway {
namespace simulator {

struct HttpRequest {
  std::string method;
  std::string path;
  std::string body;
};

struct HttpResponse {
  int status = 200;
  std::string content_type = "application/json";
  std::string body;
};

// 极简 HTTP/1.1 服务，只支持仿真控制台需要的 GET/POST + 静态文件，
// 仅监听本机、单用户调试用，故不做 keep-alive / chunked / TLS。
class HttpServer {
 public:
  // 返回 false 表示路径不由 handler 处理，转去找静态文件
  using Handler = std::function<bool(const HttpRequest&, HttpResponse*)>;

  ~HttpServer();

  bool Start(int port, const std::string& web_root, Handler handler);
  void Stop();

 private:
  void AcceptLoop();
  void HandleConnection(int fd);
  bool ServeStatic(const std::string& path, HttpResponse* response) const;

 private:
  int listen_fd_ = -1;
  int port_ = 0;
  std::string web_root_;
  Handler handler_;
  std::thread thread_;
  std::atomic<bool> running_{false};
};

}  // namespace simulator
}  // namespace deepway

#endif  // SIMULATOR_SCENARIO_SIMULATOR_SERVER_HTTP_SERVER_H_
