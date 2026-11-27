#ifndef MOTIONCONTROL_ARM_CONFIG_H
#define MOTIONCONTROL_ARM_CONFIG_H
// Everything configurable about one arm, read from config/arm1.json or
// config/arm2.json: port, baud rate, bilateral role, dynamics model, and per
// joint the motor ID, gains, nominal inertia, friction, DOB cutoff, current
// limit and gravity compensation.
#include <array>
#include <cstdint>
#include <string>
#include <vector>
#include "crane_parameters.h"

struct joint_settings
{
  uint8_t id = 0;              // Dynamixel ID
  bool active = true;          // false: read only, never sent current
  bool inertia_from_model = false; // true: J_eff from the posture-dependent model (Joint1..Joint3 only)
  double inertia = 0.0;        // nominal inertia J_n [kg m^2] when not from the model
  bool gravity = false;        // subtract the model's gravity torque (Joint2..Joint4 only)
  double friction_D = 0.0;     // viscous friction [Nm s/rad]
  double dob_cutoff = 20.0;    // DOB cutoff g_dis [rad/s]
  double kp = 0.0, kd = 0.0, kf = 0.0; // position-control gains (Kp_eff = J/2*kp, Kd_eff = J/2*kd, Kf_eff = kf/2)
  double current_limit_mA = 0.0;       // goal-current clip [mA]
};

struct arm_config
{
  std::string name;           // file name without .json, e.g. "arm1"
  std::string file;           // full path it was read from
  bool enabled = false;       // false: not connected, not shown, not controlled
  std::string bilateral_role; // "master" or "slave" (not used by any controller yet)
  std::string port;           // for this OS
  int baudrate = 3000000;
  crane::dynamics_model dynamics;
  std::array<joint_settings, crane::NUM_JOINTS> joints{}; // in crane::JOINT_NAMES order
};

// Reads <dir>/<name>.json. Throws std::runtime_error naming the file and the
// field on a missing field or a bad value.
arm_config load_arm_config(const std::string &dir, const std::string &name);

// Loads arm1 and arm2, and checks they don't use the same port.
std::vector<arm_config> load_arm_configs(const std::string &dir);
#endif // MOTIONCONTROL_ARM_CONFIG_H
