#include "controller.h"
#include <algorithm>
#include <array>
#include <cmath>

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

// ----------------------------------------------------------------------------
// POSITION CONTROL SETTINGS -- edit these
// ----------------------------------------------------------------------------
// Fixed target angle for each joint [deg], in the same raw frame the motors
// report (2048 ticks = 180 deg). Order: Joint1..Joint7, Gripper.
// CHECK THESE ON YOUR ROBOT BEFORE RUNNING.
constexpr std::array<double, NUM_JOINTS> TARGET_POSITION_DEG = {
    180.0, // Joint1
    180.0, // Joint2
    180.0, // Joint3
    180.0, // Joint4
    180.0, // Joint5
    180.0, // Joint6
    180.0, // Joint7
    180.0, // Gripper
};

// Time to move from the posture at mode entry to the target [s].
// A 5th-order (minimum-jerk) profile is used. Set to 0.0 for a pure step.
constexpr double MOVE_DURATION_S = 3.0;

void mc::control::register_controller()
{
  /* ######################## Position Control (PD + RFOB force term + DOB) ######################## */
  // Same control law as dob_test_unified.cpp:
  //   Kp_eff = J_eff/2 * Kp,  Kd_eff = J_eff/2 * Kd,  Kf_eff = 0.5 * Kf
  //   tau_ref = Kp_eff (x_cmd - x) + Kd_eff (dx_cmd - dx) + Kf_eff (0 - tau_res)
  //   tau_out = tau_ref + tau_dis_hat
  // J_eff, tau_res are computed in system_controller::read_sensor(),
  // tau_dis_hat is updated by the ZOH DOB after this function returns.
  controller[mc::position_control] = [](robot_system &robot)
  {
    static std::array<double, NUM_JOINTS> x_start{};
    static double t = 0.0;

    if (robot.step() == 0) // first cycle after entering this mode
    {
      t = 0.0;
      for (int i = 0; i < NUM_JOINTS; ++i)
        x_start[i] = x_res(i);
    }
    else
    {
      t += robot.sampling_time;
    }

    // Minimum-jerk interpolation s(t) in [0,1]
    double s = 1.0, ds = 0.0;
    if (MOVE_DURATION_S > 0.0)
    {
      const double r = std::clamp(t / MOVE_DURATION_S, 0.0, 1.0);
      s = r * r * r * (10.0 - 15.0 * r + 6.0 * r * r);
      ds = (r < 1.0) ? 30.0 * r * r * (1.0 - r) * (1.0 - r) / MOVE_DURATION_S : 0.0;
    }

    for (int i = 0; i < NUM_JOINTS; ++i)
    {
      if (!is_active(i))
      {
        f_ref(i) = 0.0;
        f_out(i) = 0.0;
        continue;
      }

      const double x_target = TARGET_POSITION_DEG[i] * M_PI / 180.0;
      x_cmd(i) = x_start[i] + (x_target - x_start[i]) * s;
      dx_cmd(i) = (x_target - x_start[i]) * ds;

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
