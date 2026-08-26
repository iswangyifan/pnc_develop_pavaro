/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#include <filesystem>
#include <iostream>
#include <string>
#include <unordered_map>

#include "pavaro/recorder/ebag.h"

namespace {

using apollo::os::computing::ebag::BagMode;
using apollo::os::computing::ebag::EBag;

struct Options {
  std::string input;
  std::string output;
  uint64_t max_messages = 0;
  std::unordered_map<std::string, std::string> remaps;
};

struct TopicStats {
  std::string datatype;
  std::string descriptor;
  uint64_t count = 0;
  uint64_t payload_bytes = 0;
  uint64_t payload_digest = 0;
};

uint64_t MessageDigest(const apollo::os::computing::ebag::Time& time,
                       const std::string& payload) {
  uint64_t digest = 1469598103934665603ULL;
  const auto update = [&digest](const uint8_t* bytes, size_t count) {
    for (size_t i = 0; i < count; ++i) {
      digest ^= bytes[i];
      digest *= 1099511628211ULL;
    }
  };
  update(reinterpret_cast<const uint8_t*>(&time.sec), sizeof(time.sec));
  update(reinterpret_cast<const uint8_t*>(&time.nsec), sizeof(time.nsec));
  update(reinterpret_cast<const uint8_t*>(payload.data()), payload.size());
  return digest;
}

bool RecordMessage(const std::string& topic, const std::string& datatype,
                   const std::string& descriptor,
                   const apollo::os::computing::ebag::Time& time,
                   const std::string& payload,
                   std::unordered_map<std::string, TopicStats>* stats) {
  auto& entry = (*stats)[topic];
  if (entry.count == 0) {
    entry.datatype = datatype;
    entry.descriptor = descriptor;
  } else if (entry.datatype != datatype || entry.descriptor != descriptor) {
    std::cerr << "Multiple incompatible message definitions map to topic: "
              << topic << std::endl;
    return false;
  }
  ++entry.count;
  entry.payload_bytes += payload.size();
  entry.payload_digest += MessageDigest(time, payload);
  return true;
}

bool VerifyOutput(const std::string& output_path,
                  const std::unordered_map<std::string, TopicStats>& expected,
                  uint64_t expected_total) {
  EBag output;
  if (!output.Open(output_path, BagMode::BAG_READ)) {
    std::cerr << "Cannot reopen output ebag for verification: " << output_path
              << std::endl;
    return false;
  }
  output.CreatePlayIndexs({});
  std::unordered_map<std::string, TopicStats> actual;
  uint64_t actual_total = 0;
  bool success = true;
  for (const auto& message : output.ReadMessageIndexs()) {
    std::string payload;
    if (!output.ReadMessageDataIntoString(message.index_entry, payload) ||
        !RecordMessage(message.conn->topic, message.conn->datatype,
                       message.conn->msg_def, message.index_entry.time, payload,
                       &actual)) {
      success = false;
      break;
    }
    ++actual_total;
  }
  output.Close();
  if (!success || actual_total != expected_total || actual.size() != expected.size()) {
    std::cerr << "Verification failed: expected " << expected_total
              << " messages in " << expected.size() << " topics, got "
              << actual_total << " messages in " << actual.size() << " topics"
              << std::endl;
    return false;
  }
  for (const auto& [topic, expected_stats] : expected) {
    const auto found = actual.find(topic);
    if (found == actual.end() || found->second.count != expected_stats.count ||
        found->second.payload_bytes != expected_stats.payload_bytes ||
        found->second.payload_digest != expected_stats.payload_digest ||
        found->second.datatype != expected_stats.datatype ||
        found->second.descriptor != expected_stats.descriptor) {
      std::cerr << "Verification failed for topic: " << topic << std::endl;
      if (found != actual.end()) {
        std::cerr << "  expected count/bytes/digest: " << expected_stats.count
                  << '/' << expected_stats.payload_bytes << '/'
                  << expected_stats.payload_digest << ", actual: "
                  << found->second.count << '/' << found->second.payload_bytes
                  << '/' << found->second.payload_digest << std::endl;
        std::cerr << "  expected type/descriptor bytes: "
                  << expected_stats.datatype << '/'
                  << expected_stats.descriptor.size() << ", actual: "
                  << found->second.datatype << '/'
                  << found->second.descriptor.size() << std::endl;
      }
      return false;
    }
  }
  std::cout << "Verified " << actual_total
            << " messages: payloads, timestamps, types, and descriptors match"
            << std::endl;
  return true;
}

void PrintUsage(const char* program) {
  std::cerr << "Usage: " << program
            << " --input <source.ebag> --output <target.ebag>"
               " --map <source_topic>=<target_topic> [--map ...]"
               " [--max-messages <count>]"
            << std::endl;
}

bool ParseMap(const std::string& value, std::string* source,
              std::string* target) {
  const std::string::size_type equal = value.find('=');
  if (equal == std::string::npos || equal == 0 ||
      equal == value.size() - 1) {
    return false;
  }
  *source = value.substr(0, equal);
  *target = value.substr(equal + 1);
  return source->front() == '/' && target->front() == '/';
}

bool ParseOptions(int argc, char* argv[], Options* options) {
  for (int i = 1; i < argc; ++i) {
    const std::string argument(argv[i]);
    if ((argument == "--input" || argument == "--output" ||
         argument == "--map" || argument == "--max-messages") &&
        i + 1 >= argc) {
      return false;
    }
    if (argument == "--input") {
      options->input = argv[++i];
    } else if (argument == "--output") {
      options->output = argv[++i];
    } else if (argument == "--map") {
      std::string source;
      std::string target;
      if (!ParseMap(argv[++i], &source, &target) ||
          !options->remaps.emplace(source, target).second) {
        return false;
      }
    } else if (argument == "--max-messages") {
      try {
        options->max_messages = std::stoull(argv[++i]);
      } catch (const std::exception&) {
        return false;
      }
    } else {
      return false;
    }
  }
  return !options->input.empty() && !options->output.empty() &&
         !options->remaps.empty();
}

bool Remap(const Options& options) {
  namespace fs = std::filesystem;
  const fs::path input_path(options.input);
  const fs::path output_path(options.output);
  const fs::path partial_path(options.output + ".partial");
  if (!fs::is_regular_file(input_path)) {
    std::cerr << "Input ebag does not exist: " << input_path << std::endl;
    return false;
  }
  if (fs::exists(output_path)) {
    std::cerr << "Refusing to overwrite ebag: " << output_path << std::endl;
    return false;
  }
  std::error_code error;
  fs::create_directories(output_path.parent_path(), error);
  if (error) {
    std::cerr << "Cannot create output directory: " << error.message()
              << std::endl;
    return false;
  }
  fs::remove(partial_path, error);
  error.clear();

  EBag input;
  EBag output;
  bool output_open = false;
  if (!input.Open(options.input, BagMode::BAG_READ)) {
    std::cerr << "Cannot open input ebag: " << options.input << std::endl;
    return false;
  }
  if (!output.Open(partial_path.string(), BagMode::BAG_WRITE)) {
    std::cerr << "Cannot create output ebag: " << partial_path << std::endl;
    input.Close();
    return false;
  }
  output_open = true;

  uint64_t message_count = 0;
  uint64_t remapped_count = 0;
  std::unordered_map<std::string, TopicStats> expected;
  bool success = true;
  input.CreatePlayIndexs({});
  for (const auto& message : input.ReadMessageIndexs()) {
    if (options.max_messages != 0 && message_count >= options.max_messages) {
      break;
    }
    const auto remap = options.remaps.find(message.conn->topic);
    const std::string& target_topic =
        remap == options.remaps.end() ? message.conn->topic : remap->second;
    std::string payload;
    if (!input.ReadMessageDataIntoString(message.index_entry, payload) ||
        !RecordMessage(target_topic, message.conn->datatype,
                       message.conn->msg_def, message.index_entry.time, payload,
                       &expected) ||
        !output.Write(target_topic, message.index_entry.time,
                      reinterpret_cast<const uint8_t*>(payload.data()),
                      static_cast<uint32_t>(payload.size()),
                      // EBag v201's parameter names are misleading: the
                      // fifth argument is persisted as msg_def and the sixth
                      // as datatype.  Preserve the original connection.
                      message.conn->msg_def, message.conn->datatype)) {
      std::cerr << "Failed to copy message #" << message_count << " from "
                << message.conn->topic << std::endl;
      success = false;
      break;
    }
    ++message_count;
    remapped_count += remap != options.remaps.end();
  }
  if (output_open) output.Close();
  input.Close();
  if (!success) {
    fs::remove(partial_path, error);
    return false;
  }
  fs::rename(partial_path, output_path, error);
  if (error) {
    std::cerr << "Cannot finalize output ebag: " << error.message() << std::endl;
    fs::remove(partial_path, error);
    return false;
  }
  if (!VerifyOutput(output_path.string(), expected, message_count)) {
    fs::remove(output_path, error);
    return false;
  }
  std::cout << "Copied " << message_count << " messages; remapped "
            << remapped_count << " messages to " << output_path << std::endl;
  return true;
}

}  // namespace

int main(int argc, char* argv[]) {
  Options options;
  if (!ParseOptions(argc, argv, &options)) {
    PrintUsage(argv[0]);
    return 2;
  }
  return Remap(options) ? 0 : 1;
}
