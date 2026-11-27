#ifndef MOTIONCONTROL_JOINT_H
#define MOTIONCONTROL_JOINT_H
#include <cmath>
#include <cstdint>
#include <string>
#include "arm_config.h"
#include "joint_parameter_definition.h"
#include "crane_parameters.h"

template <typename T>
struct joint
{
  T data[mc::type_size][mc::state_size] = {};
  T parameter[mc::parameter_size] = {};

  uint8_t dxl_id = 0;
  std::string name;
  bool has_gravity = false;
  bool inertia_from_model = false;
  bool active = false;

  joint(const char *joint_name, const joint_settings &s)
      : dxl_id(s.id), name(joint_name), has_gravity(s.gravity), inertia_from_model(s.inertia_from_model),
        active(s.active)
  {
    parameter[mc::damper] = s.friction_D;
    parameter[mc::g_dis] = s.dob_cutoff;
    parameter[mc::current_limit] = std::lround(s.current_limit_mA / crane::CURRENT_UNIT_MA);
    parameter[mc::nominal_inertia] = s.inertia;
    parameter[mc::k_p] = s.kp;
    parameter[mc::k_d] = s.kd;
    parameter[mc::k_f] = s.kf;
  }
};
#endif // MOTIONCONTROL_JOINT_H
