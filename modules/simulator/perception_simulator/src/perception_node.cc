/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#include "perception_node.h"

#include <limits>

#include "common/file/file.h"
#include "common/gflags/global_gflags.h"
#include "common/idm/intelligent_driver_model.h"
#include "common/math/box2d.h"
#include "common/math/curve_math.h"
#include "common/math/line_segments.h"
#include "common/time/time.h"
#include "common/util/coordinate.h"
#include "common/truck_config/truck_config_provider.h"
#include "geometry_msgs/msg/transform_stamped.hpp"
#include "simulator/common/transform_wgs84_utm/projection_tool.h"
#include "tf2/LinearMath/Quaternion.h"
#include "tf2/utils.h"
#include "tf2_ros/transform_broadcaster.h"
#include "common/gflags/global_gflags.h"

namespace deepway {
namespace simulator {

constexpr double kLeadVehicleDistance = 30.0;

using deepway::pnc::IntelligentDriverModel;
using deepway::pnc::IDMParam;
using deepway::pnc::IDMState;

PerceptionNode::PerceptionNode() : Node("perception_simulator") {
  is_use_idm_sub_ = this->create_subscription<
        geometry_msgs::msg::PoseWithCovarianceStamped>(
        "/rviz_deepway_panel/command", 1,
        std::bind(&PerceptionNode::IsUseIdmCallback, this, std::placeholders::_1));

  loc_sub_ =
    this->create_subscription<localization_msgs::msg::LocalizeOutput>(
      "/localization/output", 10,
        std::bind(&PerceptionNode::LocalizeCallback, 
                  this,
                  std::placeholders::_1));

  object_command_sub_ = this->create_subscription<
    geometry_msgs::msg::PoseWithCovarianceStamped>(
      "/rviz_deepway_panel/command", 10,
        std::bind(&PerceptionNode::ObjectCommandCallback,
                  this,
                  std::placeholders::_1));

  pred_object_pub_ =
    this->create_publisher<perception_em_msgs::msg::PredictionObstacles>(
      "/perception/em/prediction", 1);

  em_object_pub_ =
    this->create_publisher<perception_em_msgs::msg::EmObstacles>(
      "/perception/em/obstacles", 1);

   safety_object_pub_ =
    this->create_publisher<perception_em_msgs::msg::EmObstacles>(
      "/perception/em/safety_related_obstacles", 1);


  // pre_lead_vehicle_pub_ = 
  //     this->create_publisher<perception_em_msgs::msg::PredictionLeadVehicle>(
  //       "/perception/em/predictionleadervehicle", 1);

  // psc_pub_ = 
  //    this->create_publisher<platoon_control_msgs::msg::PsmState>(
  //       "/psc/state_output", 1);

  object_timer_ = rclcpp::create_timer(
    this, 
    this->get_clock(), std::chrono::milliseconds(100),
    std::bind(&PerceptionNode::ObjectTimerCallback, this));

  // v2v_loc_pub_ = this->create_publisher<localization_msgs::msg::LocalizeOutput>(
  //   "/v2v/localization/output", 1);

  // v2v_chassis_info_pub_ =
  //   this->create_publisher<chassis_msgs::msg::ChassisInfo>(
  //     "/v2v/chassis/chassis_info", 1);

  // // v2v_chassis_vehiclebodyinfo_pub_ =
  // //   this->create_publisher<chassis_msgs::msg::VehicleBodyInfo>(
  // //     "/v2v/chassis/vehicle_body", 1);

  // v2v_pnc_control_pub_ = 
  //   this->create_publisher<control_msgs::msg::Control>(
  //     "/v2v/pnc/control", 1);

  // // timer
  // timer_100Hz_ = rclcpp::create_timer(
  //   this, this->get_clock(), std::chrono::milliseconds(10),
  //   std::bind(&PerceptionNode::TimerCallback100Hz, this));

  // timer_50Hz_ = rclcpp::create_timer(
  //   this, this->get_clock(), std::chrono::milliseconds(20),
  //   std::bind(&PerceptionNode::TimerCallback50Hz, this));

  InitParam();

  // init map engine
  // if (use_map_engine_) {
  //   AINFO << "use_map_engine !";
  //   std::string dbpath = map_data_path_ + "/../map/" + map_name_ + ".db";
  //   std::string map_engine_type = "dw";  // dw kd tx
  //   deepway::map::MapEngineAdapter::get_instance().load_map(dbpath, map_engine_type);
  // } else {
  //   AINFO << "not use_map_engine !";
  //   hdmap_interface_ = HDMapInterface::GetInstance();
  //   if (!hdmap_interface_->InitHDMap(hdmap_config_file_.c_str())) {
  //     AERROR << "HDMap init failed !";
  //   }
  // }
  lead_veh_sim_time_ = this->get_clock()->now();
  AINFO << "perception simulator node created!";
}

void PerceptionNode::InitParam() {
  // load yaml param
  this->declare_parameter<std::string>("gflag_config_file_path", "");
  this->declare_parameter<std::string>("hdmap_config_file", "");
  this->declare_parameter<bool>("publish_pred_traj", true);
  this->declare_parameter<std::string>("truck_config_file", "");
  this->declare_parameter<bool>("platoon_mode", false);
  this->declare_parameter<double>("lead_vehicle_cruise_speed", 10.0);

  std::string gflag_config_file_path, truck_config_file;
  this->get_parameter("gflag_config_file_path", gflag_config_file_path);
  this->get_parameter("hdmap_config_file", hdmap_config_file_);
  this->get_parameter("publish_pred_traj", publish_pred_traj_);
  this->get_parameter("truck_config_file", truck_config_file);
  this->get_parameter("platoon_mode", platoon_mode_);
  this->get_parameter("lead_vehicle_cruise_speed", lead_vehicle_cruise_speed_);

  // default start loc, for platoon
  this->declare_parameter<double>("default_start_x", 79.8727);
  this->get_parameter("default_start_x", default_start_x_);
  this->declare_parameter<double>("default_start_y", -34.3851);
  this->get_parameter("default_start_y", default_start_y_);
  this->declare_parameter<double>("default_start_heading", -0.0152659);
  this->get_parameter("default_start_heading", default_start_heading_);
  default_start_heading_ += M_PI_2;


  // init gflag param
  pnc::File::GetGflagConfig(gflag_config_file_path);
  FLAGS_truck_config_file = truck_config_file;
  auto truck_config = deepway::pnc::TruckConfigProvider::GetConfig();
  // tractor_length_ = truck_config.tractor_config().length();
  tractor_rear_to_back_ = truck_config.tractor_config().back_overhang_length();
  this->get_parameter("use_sim_time", FLAGS_use_sim_time);

  // map
  this->declare_parameter("map_data_path", "");
  map_data_path_ = this->get_parameter("map_data_path").as_string();

  this->declare_parameter("map_name", "");
  map_name_ = this->get_parameter("map_name").as_string();

  this->declare_parameter<bool>("use_map_engine", true);
  this->get_parameter("use_map_engine", use_map_engine_);

  if (use_map_engine_) {
    AINFO << "use_map_engine !";
    std::string dbpath = map_data_path_ + "/../map/" + map_name_ + ".db";
    std::string map_engine_type = "dw";  // dw kd tx
    deepway::map::MapEngineAdapter::get_instance().load_map(dbpath, map_engine_type);
  } else {
    AINFO << "not use_map_engine !";
    hdmap_interface_ = HDMapInterface::GetInstance();
    if (!hdmap_interface_->InitHDMap(hdmap_config_file_.c_str())) {
      AERROR << "HDMap init failed !";
    }
  }

  // for platton
  if (platoon_mode_) {
    pre_lead_vehicles_pub_ = 
      this->create_publisher<perception_em_msgs::msg::PredictionLeadVehicles>(
        "/perception/em/predictionleadervehicle", 1);

    psc_pub_ = 
      this->create_publisher<platoon_control_msgs::msg::PlatoonState>(
        "/psc/state_output", 1);

    v2v_loc_pub_ = this->create_publisher<localization_msgs::msg::LocalizeOutput>(
      "/v2v/localization/output", 1);

    v2v_chassis_info_pub_ =
      this->create_publisher<chassis_msgs::msg::ChassisInfo>(
        "/v2v/data_interface/chassis/chassis_info", 1);

    v2v_pnc_control_pub_ = 
      this->create_publisher<control_msgs::msg::Control>(
        "/v2v/pnc/control", 1);

    // timer
    timer_100Hz_ = rclcpp::create_timer(
      this, this->get_clock(), std::chrono::milliseconds(10),
        std::bind(&PerceptionNode::TimerCallback100Hz, this));

    timer_50Hz_ = rclcpp::create_timer(
      this, this->get_clock(), std::chrono::milliseconds(20),
        std::bind(&PerceptionNode::TimerCallback50Hz, this));

    UpdateLeadVehicleInitState(&default_start_x_, &default_start_y_, &default_start_heading_);
    lead_vehicle_sim_.Init(
        truck_config, default_start_x_, default_start_y_, default_start_heading_, lead_vehicle_cruise_speed_);
    int lead_vehicle_id = lead_vehicle_sim_.object()->id;
    object_map_[lead_vehicle_id] = lead_vehicle_sim_.object();
  }
}

void PerceptionNode::ObjectTimerCallback() {
  // update object
  UpdateObject();

  if (platoon_mode_) {
    UpdateLeadVehicle();
    PublishPredicitonLeadVehicles();
    PublishPSMState();
  }

  // publish object
  PublishObject();

}

void PerceptionNode::IsUseIdmCallback(
    const geometry_msgs::msg::PoseWithCovarianceStamped::SharedPtr msg) {
  if (msg->header.frame_id == "idm") {
    ADEBUG << "Receive idm msg: " << msg->header.frame_id << "  "
           << msg->pose.covariance[0];
    if (msg->pose.covariance[0] > 0) {
      is_use_idm_ = true;
    } else {
      is_use_idm_ = false;
    }
  }
}

double PerceptionNode::CalculateDesiredAcceleration(
    const std::shared_ptr<Object>& target_obj,
    const pnc::LineSegments& line_segs) {

  if (target_obj->is_use_idm == false) {
    return 0.0;
  }

  // calculate current obj info
  const int target_lane_id = target_obj->nearest_lane_id;
  double target_obj_s = 0.0, target_obj_l = 0.0;
  line_segs.GetProjection({target_obj->local_x, target_obj->local_y}, 
                           &target_obj_s, &target_obj_l);
  target_obj_s += target_obj->length / 2.0;
  double min_front_distance = std::numeric_limits<double>::max();
  bool find_front_obj = false;
  double close_obj_s = 0.0, close_obj_v = 0.0;


  // calculate ego vehicle
  
  double ego_veh_s = 0.0, ego_veh_l = 0.0;

  line_segs.GetProjection({loc_x_, loc_y_}, &ego_veh_s, &ego_veh_l);
  ego_veh_s -= tractor_rear_to_back_;
  if ((ego_veh_s > target_obj_s) &&
      (std::fabs(ego_veh_l - target_obj_l) < 2.0) &&
      (ego_veh_s - target_obj_s < 100.0)) {
    find_front_obj = true;
    min_front_distance = ego_veh_s - target_obj_s;
    close_obj_s = ego_veh_s;
    close_obj_v = loc_v_;
  }

  double desired_accelerate = 0.0;
  
  // find front object
  for (auto it = object_map_.begin(); it != object_map_.end(); ++it) {
    auto& tmp_object = *it;
    if (target_obj->id == tmp_object.second->id ||
        (target_obj->is_lead_vehicle && tmp_object.second->is_lead_vehicle)) {
      continue;
    }
    if (tmp_object.second->nearest_lane_id < 0) {
      if (use_map_engine_) {
        deepway::imap::GpsCoord gps;
        ProjectionTool::convert_utm2lonlat(tmp_object.second->local_x,
                                           tmp_object.second->local_y, gps.lon,
                                           gps.lat, 50, false);
        gps.heading = tmp_object.second->local_heading - M_PI_2;
        uint32_t object_lane_id;
        deepway::map::MapEngineAdapter::get_instance().get_lane_id_by_gps(
            gps, &object_lane_id);
        auto lane_ptr =
            deepway::map::MapEngineAdapter::get_instance().get_lane_by_lane_id(
                object_lane_id);
        if (!lane_ptr) {
          continue;
        }
        tmp_object.second->nearest_lane_id = object_lane_id;
      } else {
        tmp_object.second->nearest_lane_id = hdmap_interface_->GetNearestLaneId(
            tmp_object.second->local_x, tmp_object.second->local_y,
            tmp_object.second->local_heading, tmp_object.second->nearest_lane_id);
      }
    }
    if (target_lane_id != tmp_object.second->nearest_lane_id) {
      continue;
    }
    double tmp_obj_s = 0.0, tmp_obj_l = 0.0;
    line_segs.GetProjection({tmp_object.second->local_x, tmp_object.second->local_y},
                            &tmp_obj_s, &tmp_obj_l);
    tmp_obj_s -= (tmp_object.second->length / 2.0); 
    if (tmp_obj_s - target_obj_s > 100.0 || tmp_obj_s - target_obj_s  < 5.0) {
      continue;
    }
    if (tmp_obj_s > target_obj_s) {
      find_front_obj = true;
      if (tmp_obj_s - target_obj_s < min_front_distance) {
        min_front_distance = tmp_obj_s - target_obj_s;
        // close_front_obj = tmp_object.second;
        close_obj_s = tmp_obj_s;
        close_obj_v = tmp_object.second->v;
      }
    }
  }

  if (!find_front_obj) {
    close_obj_s = 100.0 + 100.0 * target_obj->start_v;
    close_obj_v = target_obj->start_v;
    // return 0.0;
  }
  // get desired acceleration
  IDMState long_state(target_obj_s, target_obj->v, close_obj_s, close_obj_v);
  IDMParam param;
  param.kDesiredVelocity = target_obj->start_v;
  if (!IntelligentDriverModel::GetAccDesiredAcceleration(
          param, long_state, &desired_accelerate)) {
    return 0.0;
  }
  desired_accelerate = std::fmax(desired_accelerate, -param.kHardBrakingDeceleration);

  return desired_accelerate;
}

void PerceptionNode::UpdateObject() {
  // 遍历所有障碍物，如果有障碍物运行时间已经超过life time，就删除这个障碍物
  auto now_time = this->get_clock()->now();
  for (auto it = object_map_.begin(); it != object_map_.end();) {
    // do not erase lead vehicle
    if (it->second->is_lead_vehicle) {
      ++it;
      continue;
    }

    if ((now_time - it->second->start_time).seconds() > it->second->life_time) {
      it = object_map_.erase(it);
    } else {
      ++it;
    }
  }

  double delta_t = (now_time - sim_time_).seconds();

  for (auto it = object_map_.begin(); it != object_map_.end();) {
    // skip lead vehicle
    if (it->second->is_lead_vehicle) {
      ++it;
      continue;
    }

    const auto& obj = *it;
    obj.second->remaining_time =
        obj.second->life_time - (now_time - obj.second->start_time).seconds();

    // update x_ y_ heading
    if (obj.second->object_path_type == ObjectPathType::LINE) {
      obj.second->local_x += obj.second->v * std::cos(obj.second->local_heading) * delta_t;
      obj.second->local_y += obj.second->v * std::sin(obj.second->local_heading) * delta_t;
      // traj
      obj.second->trajectory.clear();
      for (double t = 0.0; t <= obj.second->traj_time;
           t += obj.second->traj_time_resolution) {
        obj.second->trajectory.emplace_back(
            obj.second->local_x + obj.second->v * std::cos(obj.second->local_heading) * t,
            obj.second->local_y + obj.second->v * std::sin(obj.second->local_heading) * t,
            obj.second->local_heading, obj.second->v, t);
      }
    }

    else if (!use_map_engine_ &&
             obj.second->object_path_type == ObjectPathType::LANE) {
      // TODO
      // cal current lane
      // update lane id if first update
      if (obj.second->nearest_lane_id < 0) {
        obj.second->nearest_lane_id = hdmap_interface_->GetNearestLaneId(
            obj.second->local_x, obj.second->local_y, obj.second->local_heading,
            obj.second->nearest_lane_id);
      }

      if (obj.second->nearest_lane_id < 0) {
        it = object_map_.erase(it);
        continue;
      }
      // ADEBUG << "object info: id: " << obj.second->id << " , x: " << obj.second->x 
      //        << " , y: " << obj.second->y << " , vehicle x: " << obj.second->vehicle_x
      //        << " , vehcle y: " << obj.second->vehicle_y;
      

      auto points = hdmap_interface_->GetHDMap()
                        ->hdmap_lanes_map[obj.second->nearest_lane_id]
                        .center_line;
      double succ_lane_length = 0.0;
      auto succ_ids =
          hdmap_interface_->GetSuccessorIds(obj.second->nearest_lane_id);

      if (succ_ids == nullptr) {
        it = object_map_.erase(it);
        continue;
      }

      while (succ_lane_length < obj.second->v * obj.second->traj_time &&
             succ_ids) {
        int id = succ_ids->front();
        const auto& succ_lane = hdmap_interface_->GetLane(id);
        points.insert(points.end(), succ_lane.center_line.begin(),
                      succ_lane.center_line.end());
        succ_lane_length += succ_lane.length;
        succ_ids = hdmap_interface_->GetSuccessorIds(id);
      }

      // cal projection s on lane_center
      pnc::LineSegments line_segs(points);

      double s, l;
      int index;
      line_segs.GetProjection({obj.second->local_x, obj.second->local_y}, &s, &l);
      double acc = CalculateDesiredAcceleration(obj.second, line_segs);
      double next_s =
          s + obj.second->v * delta_t + acc * delta_t * delta_t / 2.0;
      double next_v = obj.second->v + acc * delta_t;
      double next_x, next_y;
      line_segs.GetXY(next_s, &next_x, &next_y);
      obj.second->local_heading = (pnc::Vec2d(next_x, next_y) -
                                   pnc::Vec2d(obj.second->local_x, obj.second->local_y))
                                      .Angle();
      obj.second->local_x = next_x;
      obj.second->local_y = next_y;
      obj.second->v = next_v;

      // fix static obs direction problem
      if (obj.second->v < 1e-3) {
        double t_next_x, t_next_y;
        line_segs.GetXY(next_s + 2.0, &t_next_x, &t_next_y);
        obj.second->local_heading = (pnc::Vec2d(t_next_x, t_next_y) -
                                     pnc::Vec2d(obj.second->local_x, obj.second->local_y))
                                        .Angle();
      }

      // traj
      obj.second->trajectory.clear();
      for (double t = 0.0; t <= obj.second->traj_time;
           t += obj.second->traj_time_resolution) {
        // next_v = obj.second->v + acc * t;
        double step_s = next_s + obj.second->v * t;
        if (step_s > line_segs.Length()) {
          break;
        }
        line_segs.GetXY(step_s, &next_x, &next_y, &index);

        double step_heading = 0.0;
        if (index < points.size() - 1) {
          step_heading = (points[index + 1] - points[index]).Angle();
        } else {
          step_heading = (points[index] - points[index - 1]).Angle();
        }
        obj.second->trajectory.emplace_back(next_x, next_y, step_heading,
                                            obj.second->v, t);
      }

      // update lane id
      obj.second->nearest_lane_id = hdmap_interface_->GetNearestLaneId(
          obj.second->local_x, obj.second->local_y, obj.second->local_heading,
          obj.second->nearest_lane_id);
    }

    else if (use_map_engine_ &&
             obj.second->object_path_type == ObjectPathType::LANE) {
      // (1)compute gps
      deepway::imap::GpsCoord gps;
      ProjectionTool::convert_utm2lonlat(
          obj.second->local_x, obj.second->local_y, 
          gps.lon, gps.lat, 50, false);
      gps.heading = obj.second->local_heading - M_PI_2;

      // (2)compute lanes
      uint32_t current_lane_id;
      deepway::map::MapEngineAdapter::get_instance().get_lane_id_by_gps(
          gps, &current_lane_id);
      auto lane_ptr =
          deepway::map::MapEngineAdapter::get_instance().get_lane_by_lane_id(
              current_lane_id);
      obj.second->nearest_lane_id = current_lane_id;

      if (lane_ptr == nullptr) {
        AERROR << "object heading is error, it will be remove";
        it = object_map_.erase(it);
        continue;
      }

      if (obj.second->line_segs == nullptr) {
        // (3)compute points
        std::vector<pnc::Vec2d> points;
        // double succ_length = 0.0;
        while (lane_ptr) {
          const auto& geo = lane_ptr->get_geometry();
          for (const auto& it : geo) {
            // lon_lat to utm
            double utm_x, utm_y;
            ProjectionTool::convert_lonlat2utm(
                double(it.x) / 1e7, double(it.y) / 1e7, utm_x, utm_y);
            points.emplace_back(std::move(utm_x), std::move(utm_y));
          }

          // if (succ_length > (obj.second->v * obj.second->traj_time)) {
          //   break;
          // }
          auto succ_ids = lane_ptr->get_successor_lanes_ids();
          if (!succ_ids.empty()) {
            lane_ptr = deepway::map::MapEngineAdapter::get_instance()
                           .get_lane_by_lane_id(succ_ids.front());
            // if (lane_ptr) {
            //   succ_length += (lane_ptr->get_length() / 100.0);
            // }
          } else {
            break;
          }
        }
        // AERROR << "succ_length: " << succ_length;
        // (3)compute projection
        obj.second->line_segs = std::make_shared<pnc::LineSegments>(points);
      }

      auto& line_segs = *(obj.second->line_segs);
      const auto& points = obj.second->line_segs->GetPoints();

      double s, l;
      int index;
      line_segs.GetProjection({obj.second->local_x, obj.second->local_y}, &s, &l);
      double acc = CalculateDesiredAcceleration(obj.second, line_segs);
      double next_v = obj.second->v  + delta_t * acc;
      double next_s = s + obj.second->v * delta_t + acc * delta_t * delta_t / 2.0;
      double next_x, next_y;
      line_segs.GetXY(next_s, &next_x, &next_y);
      double project_x, project_y;
      line_segs.GetXY(s, &project_x, &project_y);
      obj.second->local_heading =
          (pnc::Vec2d(next_x, next_y) - pnc::Vec2d(project_x, project_y))
              .Angle();
      obj.second->local_x = next_x;
      obj.second->local_y = next_y;
      obj.second->v = next_v;

      // fix static obs direction problem
      if (obj.second->v < 1e-3) {
        double t_next_x, t_next_y;
        line_segs.GetXY(next_s + 2.0, &t_next_x, &t_next_y);
        obj.second->local_heading = (pnc::Vec2d(t_next_x, t_next_y) -
                                     pnc::Vec2d(obj.second->local_x, obj.second->local_y))
                                         .Angle();
      }

      // (4)update x y heading and pre_traj
      obj.second->trajectory.clear();
      for (double t = 0.0; t <= obj.second->traj_time;
           t += obj.second->traj_time_resolution) {
        double step_s = next_s + obj.second->v * t;
        if (step_s > line_segs.Length()) {
          if (t < 1.0) {
            obj.second->object_path_type = ObjectPathType::LINE;
          }
          break;
        }
        line_segs.GetXY(step_s, &next_x, &next_y, &index);

        double step_heading = 0.0;
        if (index < points.size() - 1) {
          step_heading = (points[index + 1] - points[index]).Angle();
        } else {
          step_heading = (points[index] - points[index - 1]).Angle();
        }
        obj.second->trajectory.emplace_back(next_x, next_y, step_heading,
                                            obj.second->v, t);
      }
    }
    // else if(){
    //   //TODO
    // }

    ++it;
  }

  // update sim_time
  sim_time_ = now_time;
}

void PerceptionNode::UpdateLeadVehicleInitState(
    double* const x, double* const y, double* const theta) {
  if (use_map_engine_) {
    deepway::imap::GpsCoord gps;
    ProjectionTool::convert_utm2lonlat(
        *x, *y, gps.lon, gps.lat, 50, false);
    gps.heading = *theta - M_PI_2;

    uint32_t current_lane_id;
      deepway::map::MapEngineAdapter::get_instance().get_lane_id_by_gps(
          gps, &current_lane_id);
    auto lane_ptr =
        deepway::map::MapEngineAdapter::get_instance().get_lane_by_lane_id(
            current_lane_id);

    if (lane_ptr == nullptr) {
      return;
    }


    std::vector<pnc::Vec2d> points;
    while (lane_ptr) {
      const auto& geo = lane_ptr->get_geometry();
      for (const auto& it : geo) {
          // lon_lat to utm
        double utm_x, utm_y;
        ProjectionTool::convert_lonlat2utm(
              double(it.x) / 1e7, double(it.y) / 1e7, utm_x, utm_y);
        points.emplace_back(std::move(utm_x), std::move(utm_y));
      }
        
      auto succ_ids = lane_ptr->get_successor_lanes_ids();
      if (!succ_ids.empty()) {
        lane_ptr = deepway::map::MapEngineAdapter::get_instance()
                      .get_lane_by_lane_id(succ_ids.front());
      } else {
        break;
      }
    }

    pnc::LineSegments line_segs(points);
    double s, l;
    int index;
    line_segs.GetProjection({*x, *y}, &s, &l);
    double next_s = s + kLeadVehicleDistance;
    double next_x, next_y;
    line_segs.GetXY(next_s, &next_x, &next_y);
    double project_x, project_y;
    line_segs.GetXY(next_s - 0.1, &project_x, &project_y);
    *theta = (pnc::Vec2d(next_x, next_y) - pnc::Vec2d(project_x, project_y)).Angle();
    *x = next_x;
    *y = next_y;
  } else {
    int lane_id = hdmap_interface_->GetNearestLaneId(*x, *y, *theta, -1);
    if (lane_id < 0) {
      return;
    }

    auto points = hdmap_interface_->GetHDMap()
                        ->hdmap_lanes_map[lane_id].center_line;
    double succ_lane_length = 0.0;
    auto succ_ids =
          hdmap_interface_->GetSuccessorIds(lane_id);

    if (succ_ids == nullptr) {
      return;
    }

    while (succ_lane_length < kLeadVehicleDistance && succ_ids) {
      int id = succ_ids->front();
      const auto& succ_lane = hdmap_interface_->GetLane(id);
      points.insert(points.end(), succ_lane.center_line.begin(),
                    succ_lane.center_line.end());
      succ_lane_length += succ_lane.length;
      succ_ids = hdmap_interface_->GetSuccessorIds(id);
    }

    // cal projection s on lane_center
    pnc::LineSegments line_segs(points);

    double s, l;
    int index;
    line_segs.GetProjection({*x, *y}, &s, &l);
    double next_s = s + kLeadVehicleDistance;
    double next_x, next_y;
    line_segs.GetXY(next_s, &next_x, &next_y);
    double project_x, project_y;
    line_segs.GetXY(next_s - 0.1, &project_x, &project_y);
    *theta = (pnc::Vec2d(next_x, next_y) - pnc::Vec2d(project_x, project_y)).Angle();
    *x = next_x;
    *y = next_y;
  }
}

void PerceptionNode::UpdateLeadVehicle() {
  auto now_time = this->get_clock()->now();
  double delta_t = (now_time - lead_veh_sim_time_).seconds();

  auto lead_vehicle_ptr = lead_vehicle_sim_.object();
  if (use_map_engine_) {
    deepway::imap::GpsCoord gps;
    ProjectionTool::convert_utm2lonlat(
        lead_vehicle_ptr->local_x, lead_vehicle_ptr->local_y, 
        gps.lon, gps.lat, 50, false);
    gps.heading = lead_vehicle_ptr->local_heading - M_PI_2;

    uint32_t current_lane_id;
      deepway::map::MapEngineAdapter::get_instance().get_lane_id_by_gps(
          gps, &current_lane_id);
    auto lane_ptr =
        deepway::map::MapEngineAdapter::get_instance().get_lane_by_lane_id(
            current_lane_id);
    lead_vehicle_ptr->nearest_lane_id = current_lane_id;

    if (lane_ptr == nullptr) {
      AERROR << "lead vehicle heading is error, it will be remove";
      lead_vehicle_ptr->local_x += lead_vehicle_ptr->v * std::cos(lead_vehicle_ptr->local_heading) * delta_t;
      lead_vehicle_ptr->local_y += lead_vehicle_ptr->v * std::sin(lead_vehicle_ptr->local_heading) * delta_t;
      // traj
      lead_vehicle_ptr->trajectory.clear();
      return;
    }

    if (lead_vehicle_ptr->line_segs == nullptr) {
      std::vector<pnc::Vec2d> points;
      while (lane_ptr) {
        const auto& geo = lane_ptr->get_geometry();
        for (const auto& it : geo) {
          // lon_lat to utm
          double utm_x, utm_y;
          ProjectionTool::convert_lonlat2utm(
              double(it.x) / 1e7, double(it.y) / 1e7, utm_x, utm_y);
          points.emplace_back(std::move(utm_x), std::move(utm_y));
        }
        
        auto succ_ids = lane_ptr->get_successor_lanes_ids();
        if (!succ_ids.empty()) {
          lane_ptr = deepway::map::MapEngineAdapter::get_instance()
                         .get_lane_by_lane_id(succ_ids.front());
        } else {
          break;
        }
      }
      lead_vehicle_ptr->line_segs = std::make_shared<pnc::LineSegments>(points);
    }

    auto& line_segs = *(lead_vehicle_ptr->line_segs);
    const auto& points = lead_vehicle_ptr->line_segs->GetPoints();

    double s, l;
    int index;
    line_segs.GetProjection({lead_vehicle_ptr->local_x, lead_vehicle_ptr->local_y}, &s, &l);
    //TODO(mpt): need to calculate acc to target speed
    double acc = CalculateDesiredAcceleration(lead_vehicle_ptr, line_segs);
    lead_vehicle_sim_.set_acc(acc);
    lead_vehicle_ptr->a = acc;

    double next_v = lead_vehicle_ptr->v  + delta_t * acc;
    double next_s = s + lead_vehicle_ptr->v * delta_t + acc * delta_t * delta_t / 2.0;
    double next_x, next_y;
    line_segs.GetXY(next_s, &next_x, &next_y);
    double project_x, project_y;
    line_segs.GetXY(s, &project_x, &project_y);
    lead_vehicle_ptr->local_heading =
        (pnc::Vec2d(next_x, next_y) - pnc::Vec2d(project_x, project_y))
            .Angle();
    lead_vehicle_ptr->local_x = next_x;
    lead_vehicle_ptr->local_y = next_y;
    lead_vehicle_ptr->v = next_v;

    // fix static obs direction problem
    if (lead_vehicle_ptr->v < 1e-3) {
      double t_next_x, t_next_y;
      line_segs.GetXY(next_s + 2.0, &t_next_x, &t_next_y);
      lead_vehicle_ptr->local_heading = (pnc::Vec2d(t_next_x, t_next_y) -
                                   pnc::Vec2d(lead_vehicle_ptr->local_x, lead_vehicle_ptr->local_y))
                                        .Angle();
    }

    lead_vehicle_ptr->trajectory.clear();
    for (double t = 0.0; t <= lead_vehicle_ptr->traj_time;
           t += lead_vehicle_ptr->traj_time_resolution) {
      double step_s = next_s + lead_vehicle_ptr->v * t;
      if (step_s > line_segs.Length()) {
        if (t < 1.0) {
          lead_vehicle_ptr->object_path_type = ObjectPathType::LINE;
        }
        break;
      }
      line_segs.GetXY(step_s, &next_x, &next_y, &index);

      double step_heading = 0.0;
      if (index < points.size() - 1) {
        step_heading = (points[index + 1] - points[index]).Angle();
      } else {
        step_heading = (points[index] - points[index - 1]).Angle();
      }
      lead_vehicle_ptr->trajectory.emplace_back(next_x, next_y, step_heading,
                                          lead_vehicle_ptr->v, t, step_s - next_s);
    }
  } else {
    if (lead_vehicle_ptr->nearest_lane_id < 0) {
      lead_vehicle_ptr->nearest_lane_id = hdmap_interface_->GetNearestLaneId(
      lead_vehicle_ptr->local_x, lead_vehicle_ptr->local_y, lead_vehicle_ptr->local_heading,
      lead_vehicle_ptr->nearest_lane_id);
    }

    if (lead_vehicle_ptr->nearest_lane_id < 0) {
      lead_vehicle_ptr->local_x += lead_vehicle_ptr->v * std::cos(lead_vehicle_ptr->local_heading) * delta_t;
      lead_vehicle_ptr->local_y += lead_vehicle_ptr->v * std::sin(lead_vehicle_ptr->local_heading) * delta_t;
      // traj
      lead_vehicle_ptr->trajectory.clear();
      return;
    }
    // ADEBUG << "object info: id: " << lead_vehicle_ptr->id << " , x: " << lead_vehicle_ptr->x 
    //        << " , y: " << lead_vehicle_ptr->y << " , vehicle x: " << lead_vehicle_ptr->vehicle_x
    //        << " , vehcle y: " << lead_vehicle_ptr->vehicle_y;
      

    auto points = hdmap_interface_->GetHDMap()
                        ->hdmap_lanes_map[lead_vehicle_ptr->nearest_lane_id]
                        .center_line;
    double succ_lane_length = 0.0;
    auto succ_ids =
          hdmap_interface_->GetSuccessorIds(lead_vehicle_ptr->nearest_lane_id);

    if (succ_ids == nullptr) {
      lead_vehicle_ptr->local_x += lead_vehicle_ptr->v * std::cos(lead_vehicle_ptr->local_heading) * delta_t;
      lead_vehicle_ptr->local_y += lead_vehicle_ptr->v * std::sin(lead_vehicle_ptr->local_heading) * delta_t;
      // traj
      lead_vehicle_ptr->trajectory.clear();
      return;
    }

    while (succ_lane_length < lead_vehicle_ptr->v * lead_vehicle_ptr->traj_time &&
           succ_ids) {
      int id = succ_ids->front();
      const auto& succ_lane = hdmap_interface_->GetLane(id);
      points.insert(points.end(), succ_lane.center_line.begin(),
                    succ_lane.center_line.end());
      succ_lane_length += succ_lane.length;
      succ_ids = hdmap_interface_->GetSuccessorIds(id);
    }

    // cal projection s on lane_center
    pnc::LineSegments line_segs(points);

    double s, l;
    int index;
    line_segs.GetProjection({lead_vehicle_ptr->local_x, lead_vehicle_ptr->local_y}, &s, &l);
    //TODO(mpt): need to calculate acc to target speed
    double acc = CalculateDesiredAcceleration(lead_vehicle_ptr, line_segs);
    lead_vehicle_sim_.set_acc(acc);
    lead_vehicle_ptr->a = acc;

    double next_s =
          s + lead_vehicle_ptr->v * delta_t + acc * delta_t * delta_t / 2.0;
    double next_v = lead_vehicle_ptr->v + acc * delta_t;
    double next_x, next_y;
    line_segs.GetXY(next_s, &next_x, &next_y);
    lead_vehicle_ptr->local_heading = (pnc::Vec2d(next_x, next_y) -
                                   pnc::Vec2d(lead_vehicle_ptr->local_x, lead_vehicle_ptr->local_y))
                                      .Angle();
    lead_vehicle_ptr->local_x = next_x;
    lead_vehicle_ptr->local_y = next_y;
    lead_vehicle_ptr->v = next_v;
    // fix static obs direction problem
    if (lead_vehicle_ptr->v < 1e-3) {
      double t_next_x, t_next_y;
      line_segs.GetXY(next_s + 2.0, &t_next_x, &t_next_y);
      lead_vehicle_ptr->local_heading = (pnc::Vec2d(t_next_x, t_next_y) -
                                     pnc::Vec2d(lead_vehicle_ptr->local_x, lead_vehicle_ptr->local_y))
                                        .Angle();
    }

    // traj
    lead_vehicle_ptr->trajectory.clear();
    for (double t = 0.0; t <= lead_vehicle_ptr->traj_time;
         t += lead_vehicle_ptr->traj_time_resolution) {
      // next_v = lead_vehicle_ptr->v + acc * t;
      double step_s = next_s + lead_vehicle_ptr->v * t;
      if (step_s > line_segs.Length()) {
        break;
      }
      line_segs.GetXY(step_s, &next_x, &next_y, &index);

      double step_heading = 0.0;
      if (index < points.size() - 1) {
        step_heading = (points[index + 1] - points[index]).Angle();
      } else {
        step_heading = (points[index] - points[index - 1]).Angle();
      }
      lead_vehicle_ptr->trajectory.emplace_back(next_x, next_y, step_heading,
                                            lead_vehicle_ptr->v, t, step_s - next_s);
    }

    // update lane id
    lead_vehicle_ptr->nearest_lane_id = hdmap_interface_->GetNearestLaneId(
        lead_vehicle_ptr->local_x, lead_vehicle_ptr->local_y, lead_vehicle_ptr->local_heading,
        lead_vehicle_ptr->nearest_lane_id);
  }

  lead_veh_sim_time_ = this->get_clock()->now();
  lead_vehicle_sim_.Update();
}

void PerceptionNode::PublishPredicitonLeadVehicles() {
  if (publish_pred_traj_) {
    auto lead_vehicle_ptr = lead_vehicle_sim_.object();

    perception_em_msgs::msg::PredictionLeadVehicles pre_lead_vehicles;
    pre_lead_vehicles.common_header.timestamp_sec = pnc::Time::NowInSeconds();
    static int pre_lead_vehicle_seq_num = 1;
    pre_lead_vehicles.common_header.sequence_num = pre_lead_vehicle_seq_num++;
    pre_lead_vehicles.common_header.module_name = "prediction";

    perception_em_msgs::msg::PredictionLeadVehicle pre_lead_vehicle;
    pre_lead_vehicle.id = lead_vehicle_ptr->id;
    pre_lead_vehicle.global_localize_state.x = lead_vehicle_ptr->local_x;
    pre_lead_vehicle.global_localize_state.y = lead_vehicle_ptr->local_y;
    pre_lead_vehicle.global_localize_state.theta = lead_vehicle_ptr->local_heading;

    pre_lead_vehicle.control_command = lead_vehicle_sim_.control();
    pre_lead_vehicle.chassis_info = lead_vehicle_sim_.chassis_info();

    perception_em_msgs::msg::PredictionObstacle po;
    // po.perception_obstacle
    po.perception_obstacle.tracking_time = lead_vehicle_ptr->remaining_time;  // for simulation
    po.perception_obstacle.timestamp = pnc::Time::NowInSeconds();
    po.perception_obstacle.id = lead_vehicle_ptr->id;
    po.perception_obstacle.position.x = lead_vehicle_ptr->local_x;
    po.perception_obstacle.position.y = lead_vehicle_ptr->local_y;
    po.perception_obstacle.position.z = 0.0;
    po.perception_obstacle.velocity.x = lead_vehicle_ptr->v * std::cos(lead_vehicle_ptr->local_heading);
    po.perception_obstacle.velocity.y = lead_vehicle_ptr->v * std::sin(lead_vehicle_ptr->local_heading);
    po.perception_obstacle.velocity.z = 0.0;
    po.perception_obstacle.acceleration.x = lead_vehicle_ptr->a;
    po.perception_obstacle.acceleration.y = 0.0;
    po.perception_obstacle.acceleration.z = 0.0;
  
    po.perception_obstacle.theta = lead_vehicle_ptr->local_heading;
    po.perception_obstacle.length = lead_vehicle_ptr->length;
    po.perception_obstacle.width = lead_vehicle_ptr->width;
    po.perception_obstacle.height = lead_vehicle_ptr->height;

    po.perception_obstacle.type =
        perception_em_msgs::msg::EmObstacle::VEHICLE;
    po.perception_obstacle.sub_type =
        perception_em_msgs::msg::EmObstacle::ST_TRUCK;

    po.perception_obstacle.lane_ids.push_back(lead_vehicle_ptr->nearest_lane_id); 
    pnc::Box2d box(lead_vehicle_ptr->local_x, lead_vehicle_ptr->local_y, lead_vehicle_ptr->local_heading,
                   lead_vehicle_ptr->length, lead_vehicle_ptr->width);
    std::vector<pnc::Vec2d> corners = box.corners();
    for (const auto &corner : corners) {
      common_msgs::msg::Point3D point;
      point.x = corner.x();
      point.y = corner.y();
      point.z = 0.0;
      po.perception_obstacle.polygon_point.push_back(std::move(point));
    }

    // po.prediction_trajectory
    // default 1 trajectory
    perception_em_msgs::msg::PredictionTrajectory pred_traj;
    pred_traj.probability = 1.0;
    for (const auto &traj_point : lead_vehicle_ptr->trajectory) {
      common_msgs::msg::TrajectoryPoint traj_point_msg;
      traj_point_msg.path_point.x = traj_point.x;
      traj_point_msg.path_point.y = traj_point.y;
      traj_point_msg.path_point.z = 0.0;
      traj_point_msg.path_point.kappa = traj_point.kappa;
      traj_point_msg.path_point.dkappa = 0.0;
      traj_point_msg.path_point.ddkappa = 0.0;
      traj_point_msg.path_point.s = traj_point.s;
      traj_point_msg.path_point.theta_sub = 0.0;  // just for trailer heading
      traj_point_msg.v = traj_point.v;
      traj_point_msg.a = 0.0;
      traj_point_msg.da = 0.0;
      traj_point_msg.relative_time = traj_point.t;
      pred_traj.trajectory.push_back(traj_point_msg);
    }
    po.prediction_trajectory.push_back(pred_traj);

    // po.intent
    // po.is_static
    if (lead_vehicle_ptr->v < 1e-3) {
      po.is_static = true;
    } else {
      po.is_static = false;
    }
    // po.is_caution
    po.is_caution = true;

    pre_lead_vehicle.prediction_obstacle = po;

    pre_lead_vehicles.pred_hmi_veh_conf = pre_lead_vehicle.pred_v2v_hmi_veh_conf;
    pre_lead_vehicles.prediction_lead_vehicle.push_back(pre_lead_vehicle);

    pre_lead_vehicles_pub_->publish(std::move(pre_lead_vehicles));
  } 
}

void PerceptionNode::TimerCallback100Hz() {
  if (platoon_mode_ && !publish_pred_traj_) {
    localization_msgs::msg::LocalizeOutput loc_msg = lead_vehicle_sim_.localize();
    v2v_loc_pub_->publish(std::move(loc_msg));

    chassis_msgs::msg::ChassisInfo chassis_msg = lead_vehicle_sim_.chassis_info();
    v2v_chassis_info_pub_->publish(std::move(chassis_msg));
  } 
}

void PerceptionNode::TimerCallback50Hz() {
  if (platoon_mode_ && !publish_pred_traj_) {  
    // chassis_msgs::msg::VehicleBodyInfo vehicle_body_msg;
    // v2v_chassis_vehiclebodyinfo_pub_->publish(std::move(vehicle_body_msg));

    control_msgs::msg::Control control_msg = lead_vehicle_sim_.control();
    v2v_pnc_control_pub_->publish(std::move(control_msg));
  } 
}

void PerceptionNode::PublishPSMState() {
  platoon_control_msgs::msg::PlatoonState platoon_state;
  platoon_state.common_header.timestamp_sec = pnc::Time::NowInSeconds();
  static int psm_state_seq_num = 1;
  platoon_state.common_header.sequence_num = psm_state_seq_num++;
  platoon_state.common_header.module_name = "psc";
  platoon_state.self_state.psm_state = platoon_control_msgs::msg::PsmState::FOLLOW_PLATOONING;
  platoon_state.target_speed = lead_vehicle_cruise_speed_ * 3.6;
  platoon_state.self_state.vehicle_id = "9999"; 
  platoon_state.self_state.vehicle_pos = 1;
  platoon_state.target_time_headway = 1.5;
  psc_pub_->publish(std::move(platoon_state));
}

void PerceptionNode::PublishObject() {
  // s and kappa
  for (const auto& object : object_map_) {
    auto obj = object.second;
    if (obj->is_lead_vehicle) {
      continue;
    }
    // s
    if (!(obj->trajectory.empty())) {
      obj->trajectory.front().s = 0.0;
    }

    for (int i = 1; i < obj->trajectory.size(); i++) {
      obj->trajectory[i].s = obj->trajectory[i - 1].s +
          std::hypot(obj->trajectory[i - 1].x - obj->trajectory[i].x,
                     obj->trajectory[i - 1].y - obj->trajectory[i].y);
    }
    // kappa
    for (int i = 1; i < int(obj->trajectory.size()) - 1; i++) {
      pnc::Vec2d p1(obj->trajectory[i - 1].x, obj->trajectory[i - 1].y);
      pnc::Vec2d p2(obj->trajectory[i].x, obj->trajectory[i].y);
      pnc::Vec2d p3(obj->trajectory[i + 1].x, obj->trajectory[i + 1].y);
      double kappa = pnc::CurveMath::ComputeCurvature(
          std::move(p1), std::move(p2), std::move(p3));
      obj->trajectory[i].kappa = std::move(kappa);
    }

    if (obj->trajectory.size() >= 2) {
      obj->trajectory.front().kappa = obj->trajectory[1].kappa;
      obj->trajectory.back().kappa =
          obj->trajectory[obj->trajectory.size() - 2].kappa;
    }
  }

  // change local to vehicle
  for (const auto& object : object_map_) {
    auto obj = object.second;
    if (obj->is_lead_vehicle) {
      continue;
    }

    // compute vehicle_x,vehicle_y,vehicle_heading
    double vehicle_x = obj->local_x, vehicle_y = obj->local_y, vehicle_heading = obj->local_heading;
    if (!FLAGS_use_utm_coordinate) {
      pnc::TransformLocalToVehicleCoord(
          loc_x_, loc_y_, loc_heading_, 
          &vehicle_x, &vehicle_y, &vehicle_heading);
    }
    obj->vehicle_x = vehicle_x;
    obj->vehicle_y = vehicle_y;
    obj->vehicle_heading = vehicle_heading;

    // compute vehicle prediction_traj
    obj->vehicle_trajectory = obj->trajectory;
    for (std::size_t i = 0; i < obj->trajectory.size(); i++) {
      vehicle_x = obj->trajectory[i].x;
      vehicle_y = obj->trajectory[i].y;
      vehicle_heading = obj->trajectory[i].theta;
      if (!FLAGS_use_utm_coordinate) {
        pnc::TransformLocalToVehicleCoord(
            loc_x_, loc_y_, loc_heading_, 
            &vehicle_x, &vehicle_y, &vehicle_heading);
      }
      obj->vehicle_trajectory[i].x = vehicle_x;
      obj->vehicle_trajectory[i].y = vehicle_y;
      obj->vehicle_trajectory[i].theta = vehicle_heading;
    }
  }

  perception_em_msgs::msg::EmObstacles em_obs = GenerateEmObs();

  if (safety_obstacles_test_)
  {
    safety_object_pub_->publish(em_obs);
  }
  

  em_object_pub_->publish(std::move(em_obs));

  if (publish_pred_traj_) {
    perception_em_msgs::msg::PredictionObstacles pred_obs = GeneratePredObs();
    pred_object_pub_->publish(std::move(pred_obs));
  }
}

perception_em_msgs::msg::PredictionObstacles PerceptionNode::GeneratePredObs() {
  perception_em_msgs::msg::PredictionObstacles pred_obs;
  // pred_obs.header.version = 99999;  // for simulation info display
  pred_obs.common_header.timestamp_sec = pnc::Time::NowInSeconds();
  static int pred_obs_seq_num = 1;
  pred_obs.common_header.sequence_num = pred_obs_seq_num++;
  pred_obs.common_header.module_name = "prediction";
  pred_obs.local_localize_state.x = loc_x_;
  pred_obs.local_localize_state.y = loc_y_;
  pred_obs.local_localize_state.theta = loc_heading_;
  for (const auto& object : object_map_) {
    auto obj = object.second;
    if (obj->is_lead_vehicle) {
      continue;
    }
    perception_em_msgs::msg::PredictionObstacle po;
    // po.perception_obstacle
    po.perception_obstacle.tracking_time =
        obj->remaining_time;  // for simulation
    po.perception_obstacle.timestamp = pnc::Time::NowInSeconds();
    po.perception_obstacle.id = obj->id;
    po.perception_obstacle.position.x = obj->vehicle_x;
    po.perception_obstacle.position.y = obj->vehicle_y;
    po.perception_obstacle.position.z = 0.0;
    po.perception_obstacle.velocity.x = obj->v * std::cos(obj->vehicle_heading);
    po.perception_obstacle.velocity.y = obj->v * std::sin(obj->vehicle_heading);
    po.perception_obstacle.velocity.z = 0.0;
    po.perception_obstacle.acceleration.x = 0.0;
    po.perception_obstacle.acceleration.y = 0.0;
    po.perception_obstacle.acceleration.z = 0.0;
    // po.perception_obstacle.position_covariance
    // po.perception_obstacle.velocity_covariance
    // po.perception_obstacle.acceleration_covariance
    po.perception_obstacle.theta = obj->vehicle_heading;
    po.perception_obstacle.length = obj->length;
    po.perception_obstacle.width = obj->width;
    po.perception_obstacle.height = obj->height;
    if (obj->object_class == ObjectType::UNKNOW) {
      po.perception_obstacle.type =
          perception_em_msgs::msg::EmObstacle::UNKNOWN;
      po.perception_obstacle.sub_type =
          perception_em_msgs::msg::EmObstacle::ST_UNKNOWN;
    } else if (obj->object_class == ObjectType::STATIC) {
      po.perception_obstacle.type =
          perception_em_msgs::msg::EmObstacle::UNKNOWN_UNMOVABLE;
      po.perception_obstacle.sub_type =
          perception_em_msgs::msg::EmObstacle::ST_UNKNOWN_UNMOVABLE;
    } else if (obj->object_class == ObjectType::PEOPLE) {
      po.perception_obstacle.type =
          perception_em_msgs::msg::EmObstacle::PEDESTRIAN;
      po.perception_obstacle.sub_type =
          perception_em_msgs::msg::EmObstacle::ST_PEDESTRIAN;
    } else if (obj->object_class == ObjectType::BICYCLE) {
      po.perception_obstacle.type =
          perception_em_msgs::msg::EmObstacle::BICYCLE;
      po.perception_obstacle.sub_type =
          perception_em_msgs::msg::EmObstacle::ST_CYCLIST;
    } else if (obj->object_class == ObjectType::CAR) {
      po.perception_obstacle.type =
          perception_em_msgs::msg::EmObstacle::VEHICLE;
      po.perception_obstacle.sub_type =
          perception_em_msgs::msg::EmObstacle::ST_CAR;
    } else if (obj->object_class == ObjectType::TRUCK) {
      po.perception_obstacle.type =
          perception_em_msgs::msg::EmObstacle::VEHICLE;
      po.perception_obstacle.sub_type =
          perception_em_msgs::msg::EmObstacle::ST_TRUCK;
    }
    po.perception_obstacle.lane_ids.push_back(obj->nearest_lane_id); 
    pnc::Box2d box(obj->vehicle_x, obj->vehicle_y, obj->vehicle_heading,
                   obj->length, obj->width);
    std::vector<pnc::Vec2d> corners = box.corners();
    for (const auto &corner : corners) {
      common_msgs::msg::Point3D point;
      point.x = corner.x();
      point.y = corner.y();
      point.z = 0.0;
      po.perception_obstacle.polygon_point.push_back(std::move(point));
    }
    // po.perception_obstacle.tracking_time
    // po.perception_obstacle.fusion_state
    // po.perception_obstacle.measurements
    // po.perception_obstacle.trajectory

    // po.prediction_trajectory
    // default 1 trajectory
    perception_em_msgs::msg::PredictionTrajectory pred_traj;
    pred_traj.probability = 1.0;
    for (const auto &traj_point : obj->vehicle_trajectory) {
      common_msgs::msg::TrajectoryPoint traj_point_msg;
      traj_point_msg.path_point.x = traj_point.x;
      traj_point_msg.path_point.y = traj_point.y;
      traj_point_msg.path_point.z = 0.0;
      traj_point_msg.path_point.kappa = traj_point.kappa;
      traj_point_msg.path_point.dkappa = 0.0;
      traj_point_msg.path_point.ddkappa = 0.0;
      traj_point_msg.path_point.s = traj_point.s;
      traj_point_msg.path_point.theta_sub = 0.0;  // just for trailer heading
      traj_point_msg.v = traj_point.v;
      traj_point_msg.a = 0.0;
      traj_point_msg.da = 0.0;
      traj_point_msg.relative_time = traj_point.t;
      pred_traj.trajectory.push_back(traj_point_msg);
    }
    po.prediction_trajectory.push_back(pred_traj);

    // po.intent
    // po.is_static
    if (obj->v < 1e-3) {
      po.is_static = true;
    } else {
      po.is_static = false;
    }
    // po.is_caution
    po.is_caution = false;

    pred_obs.prediction_obstacle.push_back(po);
  }

  return pred_obs;
}

perception_em_msgs::msg::EmObstacles PerceptionNode::GenerateEmObs() {
  perception_em_msgs::msg::EmObstacles em_obs;
  // em_obs.header.version = 99999;  // for simulation info display
  em_obs.common_header.timestamp_sec = pnc::Time::NowInSeconds();
  static int em_obs_seq_num = 1;
  em_obs.common_header.sequence_num = em_obs_seq_num++;
  em_obs.common_header.module_name = "em_obstacles";
  em_obs.localize_state.x = loc_x_;
  em_obs.localize_state.y = loc_y_;
  em_obs.localize_state.theta = loc_heading_;
  for (const auto& object : object_map_) {
    auto obj = object.second;
     if (obj->is_lead_vehicle) {
      continue;
    }
    perception_em_msgs::msg::EmObstacle po;
    po.tracking_time = obj->remaining_time;  // for simulation
    po.timestamp = pnc::Time::NowInSeconds();
    po.id = obj->id;
    po.position.x = obj->vehicle_x;
    po.position.y = obj->vehicle_y;
    po.position.z = 0.0;
    po.velocity.x = obj->v * std::cos(obj->vehicle_heading);
    po.velocity.y = obj->v * std::sin(obj->vehicle_heading);
    po.velocity.z = 0.0;
    po.acceleration.x = 0.0;
    po.acceleration.y = 0.0;
    po.acceleration.z = 0.0;
    // po.position_covariance
    // po.velocity_covariance
    // po.acceleration_covariance
    po.theta = obj->vehicle_heading;
    po.length = obj->length;
    po.width = obj->width;
    po.height = obj->height;
    if (obj->object_class == ObjectType::UNKNOW) {
      po.type = perception_em_msgs::msg::EmObstacle::UNKNOWN;
      po.sub_type = perception_em_msgs::msg::EmObstacle::ST_UNKNOWN;
    } else if (obj->object_class == ObjectType::STATIC) {
      po.type = perception_em_msgs::msg::EmObstacle::UNKNOWN_UNMOVABLE;
      po.sub_type = perception_em_msgs::msg::EmObstacle::ST_UNKNOWN_UNMOVABLE;
    } else if (obj->object_class == ObjectType::PEOPLE) {
      po.type = perception_em_msgs::msg::EmObstacle::PEDESTRIAN;
      po.sub_type = perception_em_msgs::msg::EmObstacle::ST_PEDESTRIAN;
    } else if (obj->object_class == ObjectType::BICYCLE) {
      po.type = perception_em_msgs::msg::EmObstacle::BICYCLE;
      po.sub_type = perception_em_msgs::msg::EmObstacle::ST_CYCLIST;
    } else if (obj->object_class == ObjectType::CAR) {
      po.type = perception_em_msgs::msg::EmObstacle::VEHICLE;
      po.sub_type = perception_em_msgs::msg::EmObstacle::ST_CAR;
    } else if (obj->object_class == ObjectType::TRUCK) {
      po.type = perception_em_msgs::msg::EmObstacle::VEHICLE;
      po.sub_type = perception_em_msgs::msg::EmObstacle::ST_TRUCK;
    }
    po.lane_ids.push_back(obj->nearest_lane_id); 
    pnc::Box2d box(obj->vehicle_x, obj->vehicle_y, obj->vehicle_heading,
                   obj->length, obj->width);
    std::vector<pnc::Vec2d> corners = box.corners();
    for (const auto &corner : corners) {
      common_msgs::msg::Point3D point;
      point.x = corner.x();
      point.y = corner.y();
      point.z = 0.0;
      po.polygon_point.push_back(std::move(point));
    }
    // po.tracking_time
    // po.fusion_state
    // po.measurements
    // po.trajectory

    em_obs.em_obstacle.push_back(po);
  }
  return em_obs;
}

void PerceptionNode::ObjectCommandCallback(
    const geometry_msgs::msg::PoseWithCovarianceStamped::SharedPtr msg) {
  AINFO << "Receive rviz cmd: " << msg->header.frame_id;
  int id = static_cast<int>(msg->pose.covariance[0]);
  // if (msg->header.frame_id == "delete_object") {
  //   if (object_map_.find(id) != object_map_.end()) {
  //     object_map_.erase(id);
  //   }
  // } else if (msg->header.frame_id == "start_simulation") {
  //   start_simulation_flag_ = true;
  //   start_sim_time_ = this->get_clock()->now();
  //   sim_time_ = start_sim_time_;
  //   for (const auto &obj : object_map_) {
  //     obj.second->Reset();
  //   }
  // } else if (msg->header.frame_id == "stop_simulation") {
  //   start_simulation_flag_ = false;
  //   for (const auto &obj : object_map_) {
  //     obj.second->Reset();
  //   }
  // } else
  if (msg->header.frame_id == "add_object") {
    AINFO << "add_object";
    object_map_[id] = std::make_shared<Object>(*msg);
    object_map_[id]->start_time = this->get_clock()->now();
    // transform vehicle to local
    double local_x = object_map_[id]->start_vehicle_x;
    double local_y = object_map_[id]->start_vehicle_y;
    double local_heading = object_map_[id]->start_vehicle_heading;
    // if (!FLAGS_use_utm_coordinate) {
      pnc::TransformVehicleToLocalCoord(
          loc_x_, loc_y_, loc_heading_, 
          &local_x, &local_y, &local_heading);
    // }
    object_map_[id]->local_x = local_x;
    object_map_[id]->local_y = local_y;
    object_map_[id]->local_heading = local_heading;
    object_map_[id]->is_use_idm = is_use_idm_;
    AINFO << object_map_[id]->DebugString();
  } else {
    // TODO
  }
}

void PerceptionNode::LocalizeCallback(
    const localization_msgs::msg::LocalizeOutput::SharedPtr msg) {

  loc_x_ = msg->local_localize_result.position.x;
  loc_y_ = msg->local_localize_result.position.y;
  loc_heading_ = msg->local_localize_result.euler_ypr.x;
  // loc_v_ = std::hypot(msg->local_localize_result.velocity_in_vehicle.x,
  //                     msg->local_localize_result.velocity_in_vehicle.y);

  loc_v_ = msg->local_localize_result.velocity_in_vehicle.x;

  if (use_map_engine_) {
    // update map
    deepway::imap::GpsCoord gps;
    gps.lon = msg->global_localize_result.global_level.longitude;
    gps.lat = msg->global_localize_result.global_level.latitude;
    deepway::map::MapEngineAdapter::get_instance().update_current_position(gps);
    // deepway::map::MapEngineAdapter::get_instance().update_local_map(gps);
  }
  // if (!around_map_) {
  //   around_map_ = std::make_shared<deepway::map::LocalizationAroundMap>();
  // }
  // deepway::map::MapEngineAdapter::get_instance().get_around_map((*around_map_));
}

}  // namespace simulator
}  // namespace deepway