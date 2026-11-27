#ifndef MOTIONCONTROL_CRANE_PARAMETERS_H
#define MOTIONCONTROL_CRANE_PARAMETERS_H
// ----------------------------------------------------------------------------
// CRANE-X7 fixed hardware constants and the dynamics model equations.
// Everything tunable -- port, motor IDs, gains, inertias, friction, DOB
// cutoffs, current limits and the model's masses/lengths -- is per arm in
// config/arm1.json and config/arm2.json (see arm_config.h).
// ----------------------------------------------------------------------------
#ifndef _USE_MATH_DEFINES
#define _USE_MATH_DEFINES
#endif
#include <array>
#include <cmath>
#include <cstdint>

namespace crane
{
  // ---------------------------------------------------------------- hardware
  constexpr int MAX_ARMS = 2;
  constexpr float PROTOCOL_VERSION = 2.0f;

  constexpr double CONTROL_HZ = 500.0;
  constexpr double CONTROL_DT = 1.0 / CONTROL_HZ;
  constexpr double IO_HZ = 500.0;
  constexpr double IO_DT = 1.0 / IO_HZ;
  // If the control loop has not sent a new command for this long, the I/O
  // thread sends zero current instead of repeating the last (possibly large) one.
  constexpr double IO_WATCHDOG_S = 0.02;

  constexpr uint16_t ADDR_OPERATING_MODE = 11;
  constexpr uint16_t ADDR_TORQUE_ENABLE = 64;
  constexpr uint16_t ADDR_GOAL_CURRENT = 102;
  constexpr uint16_t ADDR_PRESENT_CURRENT = 126; // read together with velocity/position (126..135)
  constexpr uint16_t ADDR_PRESENT_VELOCITY = 128;
  constexpr uint16_t ADDR_PRESENT_POSITION = 132;

  constexpr uint8_t CURRENT_CONTROL_MODE = 0;

  constexpr double CURRENT_UNIT_MA = 2.69;
  constexpr double POSITION_UNIT_RAD = 2.0 * M_PI / 4096.0;
  constexpr double VELOCITY_UNIT_RAD_S = 0.229 * 2.0 * M_PI / 60.0;

  constexpr double STALL_TORQUE_NM = 4.1;
  constexpr double STALL_CURRENT_A = 2.3;
  constexpr double KT = STALL_TORQUE_NM / STALL_CURRENT_A;

  constexpr int NUM_JOINTS = 8;
  // Joint names, in order. The arm JSON files use these as keys.
  constexpr std::array<const char *, NUM_JOINTS> JOINT_NAMES = {
      "Joint1", "Joint2", "Joint3", "Joint4", "Joint5", "Joint6", "Joint7", "Gripper"};

  constexpr int JOINT1_INDEX = 0;
  constexpr int JOINT2_INDEX = 1;
  constexpr int JOINT3_INDEX = 2;
  constexpr int JOINT4_INDEX = 3;

  // ---------------------------------------------------------------- dynamics
  // Parameters of the CRANE-X7 model (Table I, Inami/Sakaino/Tsuji,
  // "Motion ReTouch"). Values come from the "dynamics" block of the arm JSON.
  struct dynamics_model
  {
    double grav = 9.81;
    double m2 = 0, m3 = 0, m4 = 0;     // link masses [kg]
    double c2 = 0, c3 = 0, c4 = 0;     // centre-of-mass distances [m]
    double l2 = 0, l3 = 0;             // link lengths [m]
    double Ix2 = 0, Ix3 = 0, Iy2 = 0;  // link inertias [kg m^2]
    double J_floor = 1e-4;             // lower bound for J_eff (J3 can approach 0 near theta4=0)
  };

  // Posture-dependent inertia of Joint1 -- Eq. (7)
  inline double dyn_J1(const dynamics_model &d, double th2, double th3, double th4)
  {
    double s2 = std::sin(th2), s2_2 = s2 * s2;
    double s4 = std::sin(th4), s4_2 = s4 * s4;
    double trig = std::cos(-2 * th2 + th3 + 2 * th4) - std::cos(2 * th2 - th3 + 2 * th4) + std::cos(2 * th2 + th3 - 2 * th4) - std::cos(2 * th2 + th3 + 2 * th4);

    return d.c2 * d.c2 * d.m2 * s2_2 + d.c3 * d.c3 * d.m3 * s2_2 + 2 * d.c3 * d.l2 * d.m3 * s2_2 - (1.0 / 8.0) * d.c4 * d.c4 * d.m4 * trig + d.c4 * d.c4 * d.m4 * s2_2 * std::sin(2 * th3) * std::sin(2 * th4) - 2 * d.c4 * d.c4 * d.m4 * s2_2 * std::sin(2 * th4) + d.c4 * d.c4 * d.m4 * s2_2 + d.c4 * d.c4 * d.m4 * s4_2 - 2 * d.c4 * d.l2 * d.m4 * std::sin(2 * th2) * std::cos(th4) + 2 * d.c4 * d.l2 * d.m4 * std::sin(th2) * std::sin(th4) * std::cos(th2) * std::cos(th3) + d.Ix2 * s2_2 + d.Ix3 * s2_2 - d.Iy2 * s2_2 + d.Iy2 + d.l2 * d.l2 * d.m3 * s2_2 + d.l2 * d.l2 * d.m4 * s2_2;
  }

  // Posture-dependent inertia of Joint2
  inline double dyn_J2(const dynamics_model &d, double th3, double th4)
  {
    double s3_2 = std::sin(th3) * std::sin(th3);
    double s4_2 = std::sin(th4) * std::sin(th4);
    return d.c2 * d.c2 * d.m2 + d.c3 * d.c3 * d.m3 + 2 * d.c3 * d.l2 * d.m3 - d.c4 * d.c4 * d.m4 * s3_2 * s4_2 + d.c4 * d.c4 * d.m4 - 2 * d.c4 * d.l2 * d.m4 * std::cos(th4) + d.Ix2 + d.Ix3 + d.l2 * d.l2 * d.m3 + d.l2 * d.l2 * d.m4;
  }

  // Posture-dependent inertia of Joint3
  inline double dyn_J3(const dynamics_model &d, double th4)
  {
    double s4 = std::sin(th4);
    return d.c4 * d.c4 * d.m4 * s4 * s4;
  }

  // Gravity vector -- Eq. (9). Only g2, g3, g4 (Joint2..Joint4) are nonzero.
  inline void dyn_gravity(const dynamics_model &d, double th2, double th3, double th4,
                          double &g2, double &g3, double &g4)
  {
    g2 = d.grav * (d.c2 * d.m2 * std::sin(th2) + d.m3 * (d.c3 + d.l2) * std::sin(th2) + d.m4 * (d.c4 * std::sin(th4) * std::cos(th2) * std::cos(th3) + (-d.c4 * std::cos(th4) + d.l2 + d.l3) * std::sin(th2)));
    g3 = -d.c4 * d.grav * d.m4 * std::sin(th2) * std::sin(th3) * std::sin(th4);
    g4 = d.c4 * d.grav * d.m4 * (std::sin(th2) * std::cos(th3) * std::cos(th4) - std::sin(th4) * std::cos(th2));
  }
} // namespace crane
#endif // MOTIONCONTROL_CRANE_PARAMETERS_H
