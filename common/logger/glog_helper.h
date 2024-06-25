/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#ifndef COMMON_LOGGER_GLOG_HELPER_H_
#define COMMON_LOGGER_GLOG_HELPER_H_

#include <gflags/gflags.h>
#include <glog/logging.h>
#include <glog/raw_logging.h>
#include <unistd.h>

#include <iostream>
#include <string>

namespace deepway {
namespace pnc {
  // void SignalHandle(const char* data, int size) {
  //   std::string str = std::string(data, size);
  //   LOG(ERROR) << str;
  // }
// class GlogHelper {
//  public:
//   explicit GlogHelper(const char* program) {
//     // int ret = 0;
//     // ret = access((std::string(FLAGS_log_dir)).c_str(), R_OK | W_OK);
//     // if (ret != 0) {
//     //   std::string str_mkdir =
//     //       "mkdir " + static_cast<std::string>(FLAGS_log_dir);
//     //   system(str_mkdir.c_str());
//     // }

//     // FLAGS_logbufsecs = 0;
//     // // // set by config
//     // // // FLAGS_stderrthreshold = google::ERROR;
//     // // // This parameter defines the maximum size to 
//     // // // which a log file can grow before Service Manager rotates to a new log file.
//     // FLAGS_max_log_size = 100;
//     // FLAGS_stop_logging_if_full_disk = true;
//     // google::InitGoogleLogging(program);
//     // google::InstallFailureSignalHandler();
//     // google::InstallFailureWriter(&SignalHandle);
//   }
//   ~GlogHelper() { google::ShutdownGoogleLogging(); }
// };

}  // namespace pnc
}  // namespace deepway

#endif  // COMMON_LOGGER_GLOG_HELPER_H_