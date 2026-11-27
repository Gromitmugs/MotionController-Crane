#ifndef MOTIONCONTROL_ROBOT_SYSTEM_H
#define MOTIONCONTROL_ROBOT_SYSTEM_H
#include <array>
#include <atomic>
#include <vector>
#include "joint.hpp"
#include "mode_definition.h"

struct robot_system
{
public:
  std::vector<joint<double>> joints;
  double sampling_time = crane::CONTROL_DT; // measured dt of the current control cycle [s]
  double time = 0.0;                        // time since start [s]

  // Written by the GUI / keyboard thread, read by the control thread.
  std::atomic<int> control_mode_request{mc::idle};
  // mc::record_mode. The GUI requests start/stop, the control loop acts on it.
  std::atomic<int> record_mode_state{mc::not_record};

  // Shown in the GUI, indexed by mc::thread::thread_list [us]
  std::array<std::atomic<long long>, mc::thread::thread_list_size> task_takt_times{};      // time spent in the task
  std::array<std::atomic<long long>, mc::thread::thread_list_size> timer_sampling_times{}; // time between task starts

  robot_system()
  {
    for (int i = 0; i < crane::NUM_JOINTS; ++i)
      joints.emplace_back(crane::JOINT_CONFIGS[i], crane::DYN_D[i]);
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
