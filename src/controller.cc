#include "controller.h"
#include <array>

using namespace crane;

// ----------------------------------------------------------------------------
// Data access macros (same style as the reference MotionController).
// They act on `jts`, the joints of the arm being computed:
//   auto &jts = robot.arms[a].joints;
// Rotary joints: x = angle [rad], f = torque [Nm]
// ----------------------------------------------------------------------------
#define x_res(n) jts[(n)].data[mc::response][mc::x]
#define dx_res(n) jts[(n)].data[mc::response][mc::dx]
#define x_cmd(n) jts[(n)].data[mc::command][mc::x]
#define dx_cmd(n) jts[(n)].data[mc::command][mc::dx]
#define f_ref(n) jts[(n)].data[mc::reference][mc::f]
#define f_out(n) jts[(n)].data[mc::output][mc::f]
#define f_dis(n) jts[(n)].data[mc::response][mc::f_dis]
#define f_res(n) jts[(n)].data[mc::response][mc::f_res]
#define inertia(n) jts[(n)].data[mc::response][mc::inertia]
#define k_p(n) jts[(n)].parameter[mc::k_p]
#define k_d(n) jts[(n)].parameter[mc::k_d]
#define k_f(n) jts[(n)].parameter[mc::k_f]
#define is_active(n) jts[(n)].active

static constexpr size_t ARM1 = 0; // robot.arms[0] is the arm from config/arm1.json

// Zero torque for one arm (torque stays enabled, so the arm is limp).
static void zero_output(std::vector<joint<double>> &jts)
{
  for (size_t i = 0; i < jts.size(); ++i)
  {
    x_cmd(i) = x_res(i);
    dx_cmd(i) = 0.0;
    f_ref(i) = 0.0;
    f_out(i) = 0.0;
  }
}

void mc::control::register_controller()
{
  /* ######################## arm1 Position Control (PD + RFOB force term + DOB) ######################## */
  // Same as dob_test_unified.cpp: the target is the posture measured when this
  // mode is entered (the original uses the posture at program start-up), held
  // with a plain step reference -- no trajectory. Only arm1 is controlled;
  // any other arm gets zero current.
  //   Kp_eff = J_eff/2 * kp,  Kd_eff = J_eff/2 * kd,  Kf_eff = 0.5 * kf   (kp, kd, kf per joint, from arm1.json)
  //   tau_ref = Kp_eff (x_cmd - x) + Kd_eff (0 - dx) + Kf_eff (0 - tau_res)
  //   tau_out = tau_ref + tau_dis_hat
  // J_eff, tau_res are computed in system_controller::read_sensor(),
  // tau_dis_hat is updated by the ZOH DOB after this function returns.
  controller[mc::arm1_position_control] = [](robot_system &robot)
  {
    static std::array<double, NUM_JOINTS> x_hold{};

    for (size_t a = 0; a < robot.arms.size(); ++a)
      if (a != ARM1)
        zero_output(robot.arms[a].joints);

    auto &jts = robot.arms[ARM1].joints;
    if (!robot.arms[ARM1].enabled())
      return;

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

      const double Kp_eff = (inertia(i) / 2.0) * k_p(i);
      const double Kd_eff = (inertia(i) / 2.0) * k_d(i);
      const double Kf_eff = 0.5 * k_f(i);

      const double tau_pd = Kp_eff * (x_cmd(i) - x_res(i)) + Kd_eff * (dx_cmd(i) - dx_res(i));
      const double tau_force = Kf_eff * (0.0 - f_res(i));

      f_ref(i) = tau_pd + tau_force;
      f_out(i) = f_ref(i) + f_dis(i);
    }
  };
}

/* Do not eliminate this function: it is the idle mode (every arm at zero current). */
void mc::control::default_controller(robot_system &robot)
{
  for (auto &arm : robot.arms)
    zero_output(arm.joints);
}
