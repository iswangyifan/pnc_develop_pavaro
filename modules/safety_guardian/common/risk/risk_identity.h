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

inline const char* RiskTypeIdToken(RiskType type) {
  switch (type) {
    case RiskType::EGO_TRAJECTORY_SANITY:
      return "ego_trajectory_sanity";
    case RiskType::EGO_SWAY:
      return "ego_sway";
    case RiskType::EGO_CROSSLANE:
      return "ego_crosslane";
    case RiskType::EGO_HARD_STEERING:
      return "ego_hard_steering";
    case RiskType::EGO_ROAD_DEPARTURE:
      return "ego_road_departure";
    case RiskType::EGO_SLIPPERY_ROAD:
      return "ego_slippery_road";
    case RiskType::EGO_ROLLOVER:
      return "ego_rollover";
    case RiskType::EGO_DRIFTING:
      return "ego_drifting";
    case RiskType::EGO_INSUFFICIENT_BRAKING:
      return "ego_insufficient_braking";
    case RiskType::FRONT_VEHICLE:
      return "front_vehicle";
    case RiskType::FRONT_VRU:
      return "front_vru";
    case RiskType::FRONT_BLIND_ZONE:
      return "front_blind_zone";
    case RiskType::SIDE_SQUEEZE:
      return "side_squeeze";
    case RiskType::SIDE_MERGING:
      return "side_merging";
    case RiskType::SIDE_VRU:
      return "side_vru";
    case RiskType::REAR_FAST_APPROACH:
      return "rear_fast_approach";
    case RiskType::MULTIPLE_VRU:
      return "multiple_vru";
    case RiskType::VRU_ABNORMAL:
      return "vru_abnormal";
    case RiskType::POTENTIAL_CUT_IN:
      return "potential_cut_in";
    case RiskType::WRONG_WAY:
      return "wrong_way";
    case RiskType::PLATOON_LEAD_FCW:
      return "platoon_lead_fcw";
    case RiskType::OCC_BODY_COLLISION:
      return "occ_body_collision";
    case RiskType::UNKNOWN:
    default:
      return "unknown";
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
  return std::string("risk/") + RiskTypeIdToken(evidence.type) + "/" +
         StableRiskIdToken(EvidenceTargetId(evidence), "global") + "/" +
         RiskDirectionIdToken(EvidenceDirection(evidence));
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
