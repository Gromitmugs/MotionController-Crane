#ifndef MOTIONCONTROL_ROBOT_SYSTEM_H
#define MOTIONCONTROL_ROBOT_SYSTEM_H
#include <array>
#include <atomic>
#include <string>
#include <vector>
#include "arm_config.h"
#include "joint.hpp"
#include "mode_definition.h"

// One CRANE-X7 arm: its config and its 8 joints.
struct arm_state
{
  arm_config cfg;
  std::vector<joint<double>> joints;

  explicit arm_state(const arm_config &c) : cfg(c)
  {
    for (int i = 0; i < crane::NUM_JOINTS; ++i)
      joints.emplace_back(crane::JOINT_NAMES[i], c.joints[i]);
  }
  bool enabled() const { return cfg.enabled; }
  const std::string &name() const { return cfg.name; }
};

struct robot_system
{
public:
  // arms[0] = arm1, arms[1] = arm2 (always both; a disabled arm is skipped everywhere)
  std::vector<arm_state> arms;
  double sampling_time = crane::CONTROL_DT; // measured dt of the current control cycle [s]
  double time = 0.0;                        // time since start [s]

  // Written by the GUI / keyboard thread, read by the control thread.
  std::atomic<int> control_mode_request{mc::idle};
  // mc::record_mode. The GUI requests start/stop, the control loop acts on it.
  std::atomic<int> record_mode_state{mc::not_record};

  // Shown in the GUI, indexed by mc::thread::thread_list [us]
  std::array<std::atomic<long long>, mc::thread::thread_list_size> task_takt_times{};      // time spent in the task
  std::array<std::atomic<long long>, mc::thread::thread_list_size> timer_sampling_times{}; // time between task starts
  // Dynamixel I/O thread of each arm [us]
  std::array<std::atomic<long long>, crane::MAX_ARMS> io_takt_us{};
  std::array<std::atomic<long long>, crane::MAX_ARMS> io_period_us{};

  explicit robot_system(const std::vector<arm_config> &configs)
  {
    for (const auto &c : configs)
      arms.emplace_back(c);
  }

  bool is_control_mode_changed() const { return control_mode_request.load() != control_mode_state_; }
  void update_control_mode() { control_mode_state_ = control_mode_request.load(); }
  mc::control_mode get_control_mode() const { return static_cast<mc::control_mode>(control_mode_state_); }

  void increase_control_step() { control_step_++; }
  void reset_control_step() { control_step_ = 0; }
  // 0 on the first cycle after a mode change -- use it to initialise a mode.
  long long step() const { return control_step_; }

private:
  int control_mode_state_ = mc::idle;
  long long control_step_ = 0;
};
#endif // MOTIONCONTROL_ROBOT_SYSTEM_H
