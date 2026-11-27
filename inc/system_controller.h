#ifndef MOTIONCONTROL_SYSTEM_CONTROLLER_H
#define MOTIONCONTROL_SYSTEM_CONTROLLER_H
#include <array>
#include <atomic>
#include <chrono>
#include <fstream>
#include <sstream>
#include <string>
#include <vector>
#include "controller.h"
#include "dynamixel_io.h"
#include "robot_system.h"
#include "telemetry.h"

class system_controller
{
public:
  // ios[a] drives robot->arms[a]; nullptr for a disabled arm.
  system_controller(robot_system *robot, std::vector<dynamixel_io *> ios) : robot_(robot), ios_(std::move(ios)) {}

  // Control loop at CONTROL_HZ until stop_requested becomes true.
  void run(const std::atomic<bool> &stop_requested);

  // Per-cycle telemetry + events (optional).
  void set_telemetry(telemetry *t) { telemetry_ = t; }

  // One status block on the console. Call from a non-real-time thread.
  void print_status();

  // Writes the CSV log collected during run().
  void save_log(const std::string &filename);

private:
  // compute_engine sub-steps, called in this order every cycle
  void read_sensor();              // measurements + posture-dependent model terms
  void calculate_output_command(); // mode handling + controller + DOB + current conversion
  void write_output();             // push goal currents to the I/O threads

  void update_disturbance_observer();
  void convert_torque_to_current();
  void record_line();
  void record_motion(); // GUI "record" button: start/stop a timestamped CSV
  void write_header(std::ostream &os);
  void write_line(std::ostream &os);
  void log_telemetry(long long exec_us, double real_dt);
  void notify(const std::string &msg); // event -> events.log + console (not from this thread)
  bool active(size_t a) const { return a < ios_.size() && ios_[a] && robot_->arms[a].enabled(); }

  struct joint_event_state
  {
    bool saturated = false;
    double sat_start = 0.0;
    double sat_peak_mA = 0.0;
    bool tracking = false;
    bool fast = false;
  };
  struct arm_event_state
  {
    std::array<joint_event_state, crane::NUM_JOINTS> joints{};
    long long io_age_us = 0;
    bool io_stale = false;
    long last_io_skipped = 0;
    long last_watchdog_cycles = 0;
  };
  telemetry *telemetry_ = nullptr;
  std::array<arm_event_state, crane::MAX_ARMS> arm_events_{};
  long late_cycles_ = 0;
  double max_late_dt_ = 0.0;
  double last_summary_t_ = 0.0;
  long status_prev_cycles_ = -1;
  std::chrono::steady_clock::time_point status_prev_time_{};

  robot_system *robot_;
  std::vector<dynamixel_io *> ios_;
  mc::control control_;
  std::ostringstream log_buffer_;
  std::ofstream record_file_;
  std::string record_filename_;
  std::atomic<long> total_control_cycles_{0};
};
#endif // MOTIONCONTROL_SYSTEM_CONTROLLER_H
