/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#include "common/file/file.h"

#include <fstream>
#include <sys/types.h>
#include <sys/stat.h>
#include <fcntl.h>
#include <stdio.h>
#include <unistd.h>
#include <iostream>
#include <string>

#include "gflags/gflags.h"
#include "common/logger/logger.h"

namespace deepway {
namespace pnc {

bool File::GetGflagConfig(const std::string& file_name) {
  google::SetCommandLineOption("flagfile", file_name.c_str());
  return true;
}

bool File::GetProtoASCIIFromFile(
    const std::string& file_name, google::protobuf::Message* message) {
  using google::protobuf::TextFormat;
  using google::protobuf::io::FileInputStream;
  using google::protobuf::io::ZeroCopyInputStream;

  int file_descriptor = open(file_name.c_str(), O_RDONLY);

  if (file_descriptor < 0) {
    return false;
  }

  ZeroCopyInputStream *input = new FileInputStream(file_descriptor);
  bool success = TextFormat::Parse(input, message);
  if (!success) {
    return false;
  }
  delete input;
  close(file_descriptor);
  return true;
}

bool File::GetProtoFromBinaryFile(
    const std::string& file_name, google::protobuf::Message* message) {
  std::fstream input(file_name, std::ios::in | std::ios::binary);
  if (!input.good()) {
    return false;
  }
  if (!message->ParseFromIstream(&input)) {
    return false;
  }
  return true;
}

void File::LogGflagConfig(const std::string& file_name) {
  std::ifstream file(file_name);
  std::string line;
  AINFO << file_name;
  if (file.is_open()) {
    while (std::getline(file, line)) {
      AINFO << line;
    }
    file.close();
  } else {
    AWARN << "Unable to open " << file_name;
  }
}

} // namespace pnc
} // namespace deepway