// BusDefines.h
#ifndef BUS_DEFINES_H
#define BUS_DEFINES_H

#include <cmath>
#include <cstdint>

namespace deepway {
namespace safety {

#define MAX_OBJ_NUM 16  // Maximum number of obstacles

#ifndef M_PI
#define M_PI 3.14159265358979323846  // double
#endif

#ifndef M_PI_F
#define M_PI_F 3.14159265358979323846f  // float
#endif

#ifndef DEG_TO_RAD_F
#define DEG_TO_RAD_F (M_PI_F / 180.0f)
#endif

#ifndef RAD_TO_DEG_F
#define RAD_TO_DEG_F (180.0f / M_PI_F)
#endif

enum class AES_LineType : uint8_t {
  kUnknown = 0,       // unknown
  kSolid = 1,         // solid line
  kDashed = 2,        // dashed line
  kDoubleDashed = 3,  // double dashed line
  kDashedSolid = 4,   // left dashed, right solid
  kSolidDashed = 5,   // left solid, right dashed
  kDoubleSolid = 6,   // double solid line
  kRoadEdge = 7       // road edge
};

enum class AES_LineColor : uint8_t {
  kUnknown = 0,  // unknown color
  kWhite = 1,    // white
  kYellow = 2,   // yellow
  kGreen = 3,    // green
  kBlue = 4,     // blue
  kRed = 5,      // red
  kOrange = 6    // orange
};

enum class AES_TargetType : uint8_t {
  kUnknown = 0,     // unknown type
  kCar = 1,         // car
  kMotorcycle = 2,  // motorcycle
  kTricycle = 3,    // tricycle
  kBicycle = 4,     // bicycle
  kAnimal = 5,      // animal
  kPedestrian = 6,  // pedestrian
  kRoadBlock = 7    // road block (e.g., cones, water barriers)
};

enum class AES_SceneType : uint8_t {
  kUnknown = 0,        // unknown scene
  kStationary = 1,     // stationary scene (target is stationary)
  kSameDirection = 2,  // same direction (target is moving in the same direction
                       // as the host vehicle)
  kCutInOut = 3,       // cut in/cut out (target is changing lanes)
  kCross = 4,    // cross (target is crossing in front of the host vehicle)
  kOncoming = 5  // oncoming (target is approaching from the opposite direction)
};

enum class AES_MotionState : uint8_t {
  kUnknown = 0,     // unknown state
  kStationary = 1,  // stationary
  kMoving = 2       // moving
};

struct AES_LineElement_T {
  uint8_t ID;  // ID
  uint8_t
      Source;  // source (0: vision, 1: map, 2: vision+map, 3: other/reserved)
  float LongDistToStart;  // host vehicle to lane line start longitudinal
                          // distance (m)
  float
      LongDistToEnd;  // host vehicle to lane line end longitudinal distance (m)
  AES_LineColor Color;  // lane line color
  float Conf;           // confidence (0~100)
  AES_LineType Type;    // lane line type
  uint8_t Status;       // status flag (bit field definition, reserved)
  bool Valid;           // Valid
  float A0;             // Polynomial constant term (lateral offset, m)
  float A1;             // First-order coefficient (heading angle, rad)
  float A2;             // Quadratic term coefficient (half of curvature, 1/m)
  float A3;             // Cubic term coefficient (curvature derivative, 1/m²)
};

struct AES_Line_T {
  AES_LineElement_T left;   // left current lane line
  AES_LineElement_T right;  // right current lane line
  AES_LineElement_T
      next_left;  // left adjacent lane line (next segment, for远视)
  AES_LineElement_T next_right;  // right adjacent lane line (next segment)
  AES_LineElement_T left_edge;   // left road edge
  AES_LineElement_T right_edge;  // right road edge
};

struct AES_AI_HostInfo {
  float AI_LeftFrontWhlSpd_kph;    // left front wheel speed (km/h)
  bool AI_LeftFrontWhlSpd_Valid;   // left front wheel speed valid flag
  float AI_LeftRearWhlSpd_kph;     // left rear wheel speed (km/h)
  bool AI_LeftRearWhlSpd_Valid;    // left rear wheel speed valid flag
  float AI_RightFrontWhlSpd_kph;   // right front wheel speed (km/h)
  bool AI_RightFrontWhlSpd_Valid;  // right front wheel speed valid flag
  float AI_RightRearWhlSpd_kph;    // right rear wheel speed (km/h)
  bool AI_RightRearWhlSpd_Valid;   // right rear wheel speed valid flag
  float AI_Host_LongAccel_mps2;    // host vehicle longitudinal acceleration
                                   // (m/s², forward is positive)
  float AI_Host_LatAccel_mps2;  // host vehicle lateral acceleration (m/s², left
                                // is positive)
  float AI_Host_YawRate_rps;  // yaw rate (rad/s, clockwise is positive)
  float AI_Host_Spd_kph;      // host vehicle speed (km/h, forward is positive)
  float AI_Host_Length;       // host vehicle length (m)
  float AI_Host_Width;        // host vehicle width (m)
  float AI_Host_DistanceFromRAtoFB;  // host vehicle distance from rear axis to
                                     // front bumper (m)
  float AI_Host_WheelBase;           // host vehicle wheelbase (m)
  float AI_HandTorque_Nm;            // steering wheel torque (Nm)
  float AI_StrWhlAng_Deg;     // steering wheel angle (degrees, left turn is
                              // positive)
  float AI_StrWhlAngSpd_Dps;  // steering wheel angle speed (degrees/second)
  float AI_EPSMed_deg;        // EPS median angle (degrees, steering wheel zero
                              // position offset)
};

struct AES_ObjElement_T {
  uint8_t ID;               // target unique ID (0~255)
  uint8_t Conf;             // confidence (0~255, 255=highest)
  AES_TargetType Type;      // target type (vehicle, pedestrian, cyclist, etc.)
  AES_SceneType SceneType;  // scene type (stationary, same direction, merging,
                            // lateral, opposite)
  AES_MotionState MotionState;  // motion state (stationary/moving)
  uint8_t TaFailCheck;  // threat assessment failure check flag (non-zero
                        // indicates risk)
  float Width;          // target width (m)
  float Length;         // target length (m)
  float Angle;  // target heading angle (rad, counter-clockwise is positive)
  float
      PosnX;  // longitudinal position (m, forward of host vehicle is positive)
  float PosnY;  // lateral position (m, left of host vehicle is positive)
  float Box_LeftBottom_LongDist;  // boundary box left bottom longitudinal
                                  // distance (m)
  float
      Box_LeftBottom_LatDist;   // boundary box left bottom lateral distance (m)
  float Box_RightTop_LongDist;  // boundary box right top longitudinal distance
                                // (m)
  float Box_RightTop_LatDist;   // boundary box right top lateral distance (m)
  float VelX_Abs_mps;     // absolute longitudinal velocity (m/s, forward is
                          // positive)
  float VelY_Abs_mps;     // absolute lateral velocity (m/s, left is positive)
  float AccelX_Abs_mps2;  // absolute longitudinal acceleration (m/s²)
  float AccelY_Abs_mps2;  // absolute lateral acceleration (m/s²)
  float VelX_Rel_mps;     // relative longitudinal velocity (m/s, approaching is
                          // negative)
  float VelY_Rel_mps;     // relative lateral velocity (m/s)
  float AccelX_Rel_mps2;  // relative longitudinal acceleration (m/s²)
  float Jerk_mps3;        // jerk (m/s³)
  float Xolc;             // lateral offset to pre-collision time (XOLC, s)
  float TTC;              // time to collision (TTC, s)
  float Age;              // target age (s)
};
struct AES_Obj_T {
  AES_ObjElement_T obstacle_Front_FCW_Car;  // front FCW vehicle target
  AES_ObjElement_T obstacle_Front_AEB_Car;  // front AEB vehicle target
  AES_ObjElement_T
      obstacle_Front_FCW_Vru;  // front FCW vulnerable road user (VRU) target
  AES_ObjElement_T
      obstacle_Front_AEB_Vru;  // front AEB vulnerable road user target
  AES_ObjElement_T obstacle_Front_FCW_Cross;  // front FCW intersection target
  AES_ObjElement_T obstacle_Front_AEB_Cross;  // front AEB intersection target
  AES_ObjElement_T obstacle_Front_FCW_OC;     // front FCW other category target
  AES_ObjElement_T obstacle_Front_AEB_OC;     // front AEB other category target
  AES_ObjElement_T obstacle_FL_FCW_Obj;       // left front FCW target
  AES_ObjElement_T obstacle_FL_AEB_Obj;       // left front AEB target
  AES_ObjElement_T obstacle_FR_FCW_Obj;       // right front FCW target
  AES_ObjElement_T obstacle_FR_AEB_Obj;       // right front AEB target
  AES_ObjElement_T obstacle_RL_FCW_Obj;       // left rear FCW target
  AES_ObjElement_T obstacle_RL_AEB_Obj;       // left rear AEB target
  AES_ObjElement_T obstacle_RR_FCW_Obj;       // right rear FCW target
  AES_ObjElement_T obstacle_RR_AEB_Obj;       // right rear AEB target
};

}  // namespace safety
}  // namespace deepway

#endif  // BUS_DEFINES_H