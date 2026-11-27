#ifndef MOTIONCONTROL_TELEMETRY_H
#define MOTIONCONTROL_TELEMETRY_H
// Always-on telemetry, for finding out afterwards why the arm misbehaved.
//
//   telemetry/<date>_<time>/telemetry.csv  one row per control cycle (500 Hz)
//   telemetry/<date>_<time>/events.log     settings + notable events
//
// The control thread only copies a sample into a buffer (push). A background
// thread writes the buffer to disk and flushes every 100 ms, so the files are
// complete up to the last ~100 ms even if the program crashes or is killed.
// Plot / summarise with: python tools/plot_telemetry.py
#include <array>
#include <atomic>
#include <fstream>
#include <mutex>
#include <string>
#include <thread>
#include <vector>
#include "crane_parameters.h"

struct telemetry_joint
{
  double x, dx, x_cmd;       // angle [rad], velocity [rad/s], target [rad]
  double f_ref, f_out;       // controller torque, total torque command (before clip) [Nm]
  double f_dis, f_res;       // DOB disturbance, reaction torque estimate [Nm]
  double inertia, gravity;   // model J_eff [kg m^2], gravity torque [Nm]
  double i_unclipped_mA;     // current asked for by f_out
  double i_cmd_mA;           // current sent (after the clip)
  double i_present_mA;       // current measured by the motor
};

struct telemetry_arm
{
  long long io_age_us;   // age of the newest Dynamixel reading when it was used
  long io_reads;         // successful sync-reads so far
  long io_skipped;       // failed sync-reads so far
  int io_comm;           // last sync-read comm result (0 = success)
  long io_watchdog;      // I/O cycles so far that sent zero current (stale command)
  std::array<telemetry_joint, crane::NUM_JOINTS> joint;
};

struct telemetry_sample
{
  double t;              // [s]
  double dt;             // measured control period used by the DOB [s]
  int mode;              // mc::control_mode
  long long step;        // cycles since the last mode change
  long long exec_us;     // time spent in read+compute+write this cycle
  std::array<telemetry_arm, crane::MAX_ARMS> arm; // only the logged arms are written
};

class telemetry
{
public:
  ~telemetry() { stop(); }

  // Creates <base_dir>/<date>_<time>/ and starts the writer thread.
  // arm_names[a] is the CSV column prefix of sample.arm[a]; an empty name
  // leaves that arm out of the CSV (disabled arm).
  bool start(const std::string &base_dir, const std::vector<std::string> &arm_names);
  void stop();

  // Control thread, every cycle. Never blocks on disk.
  void push(const telemetry_sample &s);
  // Any thread, never blocks on the console: the writer thread prints it.
  void event(double t, const std::string &msg);
  // Written to events.log without a time stamp (settings at start-up).
  void note(const std::string &msg);

  const std::string &directory() const { return dir_; }

private:
  void writer_loop();
  void write_header();
  void write_sample(const telemetry_sample &s);

  std::string dir_;
  std::vector<std::string> arm_names_;
  std::ofstream csv_;
  std::ofstream events_;
  std::mutex mutex_;
  std::vector<telemetry_sample> pending_;
  std::vector<std::string> pending_events_;
  std::thread thread_;
  std::atomic<bool> running_{false};
  long dropped_ = 0;
};
#endif // MOTIONCONTROL_TELEMETRY_H
