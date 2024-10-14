#include "lead_vehicle_sim.h"

#include <limits>

#include "common/time/time.h"

namespace deepway {
namespace simulator {

void LeadVehicleSim::Init(
    const pnc::TruckConfig& truck_config,
    const double x, const double y,
    const double theta) {
  truck_config_ = truck_config;
  SetLeadVehilceInitState(x, y, theta);
}

void LeadVehicleSim::SetLeadVehilceInitState(
    const double x, const double y,
    const double theta) {
  lead_vehicle_ptr_ = std::make_shared<Object>();

  lead_vehicle_ptr_->id = std::numeric_limits<int>::max();

  lead_vehicle_ptr_->object_class = ObjectType::TRUCK;

  lead_vehicle_ptr_->start_v = 0.0;

  lead_vehicle_ptr_->life_time = std::numeric_limits<double>::max();

  lead_vehicle_ptr_->object_path_type = ObjectPathType::LANE;

  lead_vehicle_ptr_->length = truck_config_.tractor_config().length();
  lead_vehicle_ptr_->width = truck_config_.tractor_config().width();
  lead_vehicle_ptr_->height = truck_config_.tractor_config().height();

  lead_vehicle_ptr_->start_vehicle_x = x;
  lead_vehicle_ptr_->start_vehicle_y = y;
  lead_vehicle_ptr_->start_vehicle_heading = theta;
  
  // platoon is in UTM coordinate, local is equal UTM, start state in UTM
  lead_vehicle_ptr_->local_x = lead_vehicle_ptr_->start_vehicle_x;
  lead_vehicle_ptr_->local_y = lead_vehicle_ptr_->start_vehicle_y;
  lead_vehicle_ptr_->local_heading = lead_vehicle_ptr_->start_vehicle_heading;

  lead_vehicle_ptr_->remaining_time = lead_vehicle_ptr_->life_time;
  lead_vehicle_ptr_->v = lead_vehicle_ptr_->start_v;
  lead_vehicle_ptr_->nearest_lane_id = -1;

  lead_vehicle_ptr_->is_use_idm = true;
  lead_vehicle_ptr_->is_lead_vehicle = true;
}

}  // namespace simulator
}  // namespace deepway