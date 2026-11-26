#ifndef MOTIONCONTROL_JOINT_H
#define MOTIONCONTROL_JOINT_H
#include <cstdint>
#include <string>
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
  bool active = false;

  joint(const crane::joint_config &cfg, double damper)
      : dxl_id(cfg.dxl_id), name(cfg.name), has_gravity(cfg.has_gravity), active(cfg.active)
  {
    parameter[mc::damper] = damper;
    parameter[mc::g_dis] = cfg.g_dob;
    parameter[mc::current_limit] = cfg.current_clip_raw;
  }
};
#endif // MOTIONCONTROL_JOINT_H
