/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#ifndef COMMON_LOGGER_LOGGER_H_
#define COMMON_LOGGER_LOGGER_H_

#include "glog/logging.h"
#include "glog/raw_logging.h"
#include "common/gflags/global_gflags.h"
#include "pavaro/mlog/log.h"

#ifndef MODULE_NAME
#define MODULE_NAME pnc
#endif

//#include "logutility/deepway_log_common_api.hpp"
/*
#define ADEBUG DEEPWAY_DEBUG
#define AINFO DEEPWAY_INFO
#define AWARN DEEPWAY_WARN
#define AERROR AWARN
*/
#define ADEBUG MLOG(MODULE_NAME, DEBUG)
#define AINFO MLOG(MODULE_NAME, INFO)
#define AWARN MLOG(MODULE_NAME, WARNING)
#define AERROR MLOG(MODULE_NAME, ERROR)
// #define AERROR DEEPWAY_ERROR
// #define AFATAL DEEPWAY_FATAL


// glog
// #define ADEBUG VLOG(4) << "[DEBUG] "
// #define AINFO LOG(INFO)
// #define AWARN LOG(WARNING)
// #define AERROR LOG(ERROR)
// #define AFATAL LOG(FATAL)

// LOG_IF
#define ACHECK(cond) CHECK(cond)
// #define AINFO_IF(cond) LOG_IF(INFO, cond)
// #define AWARN_IF(cond) LOG_IF(WARNING, cond)
// #define AERROR_IF(cond) LOG_IF(ERROR, cond)
// #define AFATAL_IF(cond) LOG_IF(FATAL, cond)

// // LOG_EVERY_N
// #define AINFO_EVERY(freq) LOG_EVERY_N(INFO, freq)
// #define AWARN_EVERY(freq) LOG_EVERY_N(WARNING, freq)
// #define AERROR_EVERY(freq) LOG_EVERY_N(ERROR, freq)

// #define RETURN_IF_NULL(ptr)          \
//   if (ptr == nullptr) {              \
//     AWARN << #ptr << " is nullptr."; \
//     return;                          \
//   }                                  \

// #define RETURN_VAL_IF_NULL(ptr, val) \
//   if (ptr == nullptr) {              \
//     AWARN << #ptr << " is nullptr."; \
//     return val;                      \
//   }                                  \

// #define RETURN_IF(con)               \
//   if (con) {                         \
//     AWARN << #con << " is met.";     \
//     return;                          \
//   }                                  \

// #define RETURN_VAL_IF(con, val)      \
//   if (con) {                         \
//     AWARN << #con << " is met.";     \
//     return val;                      \
//   }                                  \

// #define AWARN_TOPIC_TIMEOUT(topic, duration)           \
//   (LOG(WARNING) << "Topic: " << topic << ", timeout: " \
//   << druration)                                        \

#endif // COMMON_LOGGER_LOGGER_H_