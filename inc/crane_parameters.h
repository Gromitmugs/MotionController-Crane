#ifndef MOTIONCONTROL_CRANE_PARAMETERS_H
#define MOTIONCONTROL_CRANE_PARAMETERS_H
// ----------------------------------------------------------------------------
// CRANE-X7 hardware + dynamics parameters.
// Taken verbatim from dob_test_unified.cpp so both programs share one model.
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
#ifdef _WIN32
  constexpr const char *DEVICENAME = "COM3";
#else
  constexpr const char *DEVICENAME = "/dev/ttyUSB0";
#endif
  constexpr int BAUDRATE = 3000000;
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
  constexpr int CURRENT_CLIP_RAW = 200;

  // ---------------------------------------------------------------- dynamics
  // Table I, Inami/Sakaino/Tsuji, "Motion ReTouch"
  constexpr double GRAV = 9.81;
  constexpr double DYN_m2 = 0.0128;
  constexpr double DYN_m3 = 0.0000;
  constexpr double DYN_m4 = 0.4505;
  constexpr double DYN_c2 = 0.0002;
  constexpr double DYN_c3 = 0.0262;
  constexpr double DYN_c4 = 0.2865;
  constexpr double DYN_l2 = 0.065;
  constexpr double DYN_l3 = 0.185;
  constexpr double DYN_Ix2 = 0.0197;
  constexpr double DYN_Ix3 = 0.0197;
  constexpr double DYN_Iy2 = 0.0008;
  constexpr double J_FLOOR = 1e-4; // J3 can approach 0 near theta4=0

  // Fixed inertias for Joint4..Gripper (Table I: J4..J8)
  constexpr std::array<double, 5> DYN_J_FIXED = {0.0370, 0.0054, 0.0066, 0.0049, 0.0055};

  // Viscous friction D1..D8
  constexpr std::array<double, NUM_JOINTS> DYN_D = {
      0.0443, 0.2343, 0.0501, 0.1820, 0.0122, 0.0196, 0.0170, 0.0105};

  // DOB cutoff frequencies [rad/s]
  constexpr std::array<double, NUM_JOINTS> DYN_FC = {
      20.0, 20.0, 20.0, 20.0, 10.0, 20.0, 10.0, 30.0};

  // Table I gains (uniform for all joints, scaled by each joint's J_eff)
  constexpr double DYN_KP_RAW = 256.0;
  constexpr double DYN_KD_RAW = 32.0;
  constexpr double DYN_KF_RAW = 0.7;

  constexpr int JOINT1_INDEX = 0;
  constexpr int JOINT2_INDEX = 1;
  constexpr int JOINT3_INDEX = 2;
  constexpr int JOINT4_INDEX = 3;

  // Posture-dependent inertia -- Eq. (7)
  inline double dyn_J1(double th2, double th3, double th4)
  {
    double s2 = std::sin(th2), s2_2 = s2 * s2;
    double s4 = std::sin(th4), s4_2 = s4 * s4;
    double trig = std::cos(-2 * th2 + th3 + 2 * th4) - std::cos(2 * th2 - th3 + 2 * th4) + std::cos(2 * th2 + th3 - 2 * th4) - std::cos(2 * th2 + th3 + 2 * th4);

    return DYN_c2 * DYN_c2 * DYN_m2 * s2_2 + DYN_c3 * DYN_c3 * DYN_m3 * s2_2 + 2 * DYN_c3 * DYN_l2 * DYN_m3 * s2_2 - (1.0 / 8.0) * DYN_c4 * DYN_c4 * DYN_m4 * trig + DYN_c4 * DYN_c4 * DYN_m4 * s2_2 * std::sin(2 * th3) * std::sin(2 * th4) - 2 * DYN_c4 * DYN_c4 * DYN_m4 * s2_2 * std::sin(2 * th4) + DYN_c4 * DYN_c4 * DYN_m4 * s2_2 + DYN_c4 * DYN_c4 * DYN_m4 * s4_2 - 2 * DYN_c4 * DYN_l2 * DYN_m4 * std::sin(2 * th2) * std::cos(th4) + 2 * DYN_c4 * DYN_l2 * DYN_m4 * std::sin(th2) * std::sin(th4) * std::cos(th2) * std::cos(th3) + DYN_Ix2 * s2_2 + DYN_Ix3 * s2_2 - DYN_Iy2 * s2_2 + DYN_Iy2 + DYN_l2 * DYN_l2 * DYN_m3 * s2_2 + DYN_l2 * DYN_l2 * DYN_m4 * s2_2;
  }

  inline double dyn_J2(double th3, double th4)
  {
    double s3_2 = std::sin(th3) * std::sin(th3);
    double s4_2 = std::sin(th4) * std::sin(th4);
    return DYN_c2 * DYN_c2 * DYN_m2 + DYN_c3 * DYN_c3 * DYN_m3 + 2 * DYN_c3 * DYN_l2 * DYN_m3 - DYN_c4 * DYN_c4 * DYN_m4 * s3_2 * s4_2 + DYN_c4 * DYN_c4 * DYN_m4 - 2 * DYN_c4 * DYN_l2 * DYN_m4 * std::cos(th4) + DYN_Ix2 + DYN_Ix3 + DYN_l2 * DYN_l2 * DYN_m3 + DYN_l2 * DYN_l2 * DYN_m4;
  }

  inline double dyn_J3(double th4)
  {
    double s4 = std::sin(th4);
    return DYN_c4 * DYN_c4 * DYN_m4 * s4 * s4;
  }

  // Gravity vector -- Eq. (9). Only g2, g3, g4 are nonzero.
  inline void dyn_gravity(double th2, double th3, double th4,
                          double &g2, double &g3, double &g4)
  {
    g2 = GRAV * (DYN_c2 * DYN_m2 * std::sin(th2) + DYN_m3 * (DYN_c3 + DYN_l2) * std::sin(th2) + DYN_m4 * (DYN_c4 * std::sin(th4) * std::cos(th2) * std::cos(th3) + (-DYN_c4 * std::cos(th4) + DYN_l2 + DYN_l3) * std::sin(th2)));
    g3 = -DYN_c4 * GRAV * DYN_m4 * std::sin(th2) * std::sin(th3) * std::sin(th4);
    g4 = DYN_c4 * GRAV * DYN_m4 * (std::sin(th2) * std::cos(th3) * std::cos(th4) - std::sin(th4) * std::cos(th2));
  }

  // ---------------------------------------------------------------- joint table
  struct joint_config
  {
    uint8_t dxl_id;
    const char *name;
    bool has_gravity;
    bool active;
    double g_dob;         // DOB cutoff [rad/s]
    int current_clip_raw; // goal-current saturation [raw units]
  };

  constexpr std::array<joint_config, NUM_JOINTS> JOINT_CONFIGS = {{
      {2, "Joint1", false, true, DYN_FC[0], CURRENT_CLIP_RAW},
      {3, "Joint2", true, true, DYN_FC[1], 600},
      {4, "Joint3", true, true, DYN_FC[2], CURRENT_CLIP_RAW},
      {5, "Joint4", true, true, DYN_FC[3], 350},
      {6, "Joint5", false, true, DYN_FC[4], CURRENT_CLIP_RAW},
      {7, "Joint6", false, true, DYN_FC[5], CURRENT_CLIP_RAW},
      {8, "Joint7", false, true, DYN_FC[6], CURRENT_CLIP_RAW},
      {9, "Gripper", false, true, DYN_FC[7], CURRENT_CLIP_RAW},
  }};
} // namespace crane
#endif // MOTIONCONTROL_CRANE_PARAMETERS_H
