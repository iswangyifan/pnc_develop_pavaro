/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#ifndef SAFETY_GUARDIAN_COMMON_RISK_RISK_IDENTITY_H_
#define SAFETY_GUARDIAN_COMMON_RISK_RISK_IDENTITY_H_

#include <cctype>
#include <cstdint>
#include <string>
#include <vector>

#include "common/risk/risk_evidence.h"

namespace deepway {
namespace safety_guardian {

inline const char* RiskSourceIdToken(RiskSource source) {
  switch (source) {
    case RiskSource::COLLISION:
      return "collision";
    case RiskSource::MAIN_FUNCTION:
      return "main_function";
    case RiskSource::DYNAMICS:
      return "dynamics";
    case RiskSource::PLATOON:
      return "platoon";
    case RiskSource::INPUT_HEALTH:
      return "input_health";
    case RiskSource::PLANNING_TRAJECTORY:
      return "planning_trajectory";
    case RiskSource::WORLD_MODEL:
      return "world_model";
    case RiskSource::OCC_COLLISION:
      return "occ_collision";
    case RiskSource::NONE:
    default:
      return "none";
  }
}

inline const char* RiskDirectionIdToken(RiskDirection direction) {
  switch (direction) {
    case RiskDirection::FRONT:
      return "front";
    case RiskDirection::REAR:
      return "rear";
    case RiskDirection::LEFT:
      return "left";
    case RiskDirection::RIGHT:
      return "right";
    case RiskDirection::NONE:
    default:
      return "none";
  }
}

inline std::string StableRiskIdToken(const std::string& value,
                                     const std::string& fallback) {
  if (value.empty()) {
    return fallback;
  }
  std::string token;
  token.reserve(value.size() * 2);
  static const char kHexDigits[] = "0123456789abcdef";
  for (const char value_char : value) {
    const unsigned char character =
        static_cast<unsigned char>(value_char);
    if (std::isalnum(character) || value_char == '_' || value_char == '-' ||
        value_char == '.') {
      token.push_back(value_char);
    } else {
      token.push_back('_');
      token.push_back(kHexDigits[(character >> 4) & 0x0f]);
      token.push_back(kHexDigits[character & 0x0f]);
    }
  }
  return token.empty() ? fallback : token;
}

inline std::string BuildRiskEvidenceKey(const RiskEvidence& evidence) {
  return std::string("risk/") + RiskSourceIdToken(evidence.source) + "/" +
         StableRiskIdToken(evidence.target_id, "global") + "/" +
         RiskDirectionIdToken(evidence.direction);
}

inline void AssignRiskEvidenceIdentity(
    uint64_t frame_sequence_num,
    const std::vector<RiskEvidence>& existing_evidences,
    RiskEvidence* evidence) {
  if (evidence == nullptr) {
    return;
  }
  if (evidence->evidence_key.empty()) {
    evidence->evidence_key = BuildRiskEvidenceKey(*evidence);
  }
  if (!evidence->evidence_id.empty()) {
    return;
  }
  std::size_t occurrence = 0;
  for (const auto& existing : existing_evidences) {
    if (existing.evidence_key == evidence->evidence_key) {
      ++occurrence;
    }
  }
  evidence->evidence_id =
      "f" + std::to_string(frame_sequence_num) + "/" +
      evidence->evidence_key + "/" + std::to_string(occurrence);
}

}  // namespace safety_guardian
}  // namespace deepway

#endif  // SAFETY_GUARDIAN_COMMON_RISK_RISK_IDENTITY_H_
