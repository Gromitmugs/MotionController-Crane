#include "controller.h"
#include <array>

using namespace crane;

// ----------------------------------------------------------------------------
// Data access macros (same style as the reference MotionController)
// Rotary joints: x = angle [rad], f = torque [Nm]
// ----------------------------------------------------------------------------
#define x_res(n) robot.joints[(n)].data[mc::response][mc::x]
#define dx_res(n) robot.joints[(n)].data[mc::response][mc::dx]
#define x_cmd(n) robot.joints[(n)].data[mc::command][mc::x]
#define dx_cmd(n) robot.joints[(n)].data[mc::command][mc::dx]
#define f_ref(n) robot.joints[(n)].data[mc::reference][mc::f]
#define f_out(n) robot.joints[(n)].data[mc::output][mc::f]
#define f_dis(n) robot.joints[(n)].data[mc::response][mc::f_dis]
#define f_res(n) robot.joints[(n)].data[mc::response][mc::f_res]
#define inertia(n) robot.joints[(n)].data[mc::response][mc::inertia]
#define is_active(n) robot.joints[(n)].active

void mc::control::register_controller()
{
  /* ######################## Position Control (PD + RFOB force term + DOB) ######################## */
  // Same as dob_test_unified.cpp: the target is the posture measured when this
  // mode is entered (the original uses the posture at program start-up), held
  // with a plain step reference -- no trajectory.
  //   Kp_eff = J_eff/2 * Kp,  Kd_eff = J_eff/2 * Kd,  Kf_eff = 0.5 * Kf
  //   tau_ref = Kp_eff (x_cmd - x) + Kd_eff (0 - dx) + Kf_eff (0 - tau_res)
  //   tau_out = tau_ref + tau_dis_hat
  // J_eff, tau_res are computed in system_controller::read_sensor(),
  // tau_dis_hat is updated by the ZOH DOB after this function returns.
  controller[mc::position_control] = [](robot_system &robot)
  {
    static std::array<double, NUM_JOINTS> x_hold{};

    if (robot.step() == 0) // first cycle after entering this mode
      for (int i = 0; i < NUM_JOINTS; ++i)
        x_hold[i] = x_res(i);

    for (int i = 0; i < NUM_JOINTS; ++i)
    {
      if (!is_active(i))
      {
        f_ref(i) = 0.0;
        f_out(i) = 0.0;
        continue;
      }

      x_cmd(i) = x_hold[i];
      dx_cmd(i) = 0.0;

      const double Kp_eff = (inertia(i) / 2.0) * DYN_KP_RAW;
      const double Kd_eff = (inertia(i) / 2.0) * DYN_KD_RAW;
      const double Kf_eff = 0.5 * DYN_KF_RAW;

      const double tau_pd = Kp_eff * (x_cmd(i) - x_res(i)) + Kd_eff * (dx_cmd(i) - dx_res(i));
      const double tau_force = Kf_eff * (0.0 - f_res(i));

      f_ref(i) = tau_pd + tau_force;
      f_out(i) = f_ref(i) + f_dis(i);
    }
  };
}

/* Do not eliminate this function: it is the idle mode. */
void mc::control::default_controller(robot_system &robot)
{
  for (size_t i = 0; i < robot.joints.size(); ++i)
  {
    x_cmd(i) = x_res(i);
    dx_cmd(i) = 0.0;
    f_ref(i) = 0.0;
    f_out(i) = 0.0;
  }
}
