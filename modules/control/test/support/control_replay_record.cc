/******************************************************************************
 * Copyright 2026 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#include "support/control_replay_record.h"

#include <zlib.h>

#include <cstring>

namespace deepway {
namespace control {
namespace test {

bool ControlReplayRecord::Load(const std::string& path) {
  static constexpr char kMagic[] = "PLNREC1\n";
  gzFile in = gzopen(path.c_str(), "rb");
  if (in == nullptr) {
    return false;
  }
  auto read = [&in](void* buf, size_t size) {
    return size == 0 ||
           gzread(in, buf, static_cast<unsigned>(size)) ==
               static_cast<int>(size);
  };

  char magic[8];
  uint32_t count = 0;
  bool ok = read(magic, sizeof(magic)) &&
            std::memcmp(magic, kMagic, sizeof(magic)) == 0 &&
            read(&start_ns_, sizeof(start_ns_)) &&
            read(&end_ns_, sizeof(end_ns_)) &&
            read(&count, sizeof(count));

  messages_.clear();
  messages_.reserve(ok ? count : 0);
  for (uint32_t i = 0; ok && i < count; ++i) {
    Message msg;
    uint16_t topic_len = 0;
    uint32_t size = 0;
    ok = read(&topic_len, sizeof(topic_len));
    msg.topic.resize(topic_len);
    ok = ok && read(&msg.topic[0], topic_len) &&
         read(&msg.t_ns, sizeof(msg.t_ns)) &&
         read(&size, sizeof(size));
    msg.payload.resize(size);
    ok = ok && read(&msg.payload[0], size);
    messages_.push_back(std::move(msg));
  }
  gzclose(in);
  return ok;
}

}  // namespace test
}  // namespace control
}  // namespace deepway
