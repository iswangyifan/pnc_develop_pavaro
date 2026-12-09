/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#include "world/lane_source.h"

#include "common/logger.h"
#include "world/osm_lane_source.h"
#include "world/procedural_lane_source.h"

namespace deepway {
namespace simulator {

std::unique_ptr<LaneSource> CreateLaneSource(const LaneSourceConfig& config) {
  std::unique_ptr<LaneSource> source;
  switch (config.type()) {
    case LaneSourceConfig::PROCEDURAL:
      source.reset(new ProceduralLaneSource());
      break;
    case LaneSourceConfig::OSM:
      source.reset(new OsmLaneSource());
      break;
    default:
      AERROR << "unknown lane source type: " << config.type();
      return nullptr;
  }

  if (!source->Init(config)) {
    AERROR << "lane source init failed";
    return nullptr;
  }
  return source;
}

}  // namespace simulator
}  // namespace deepway
