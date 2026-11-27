#ifndef MOTIONCONTROL_DYNAMIXEL_IO_H
#define MOTIONCONTROL_DYNAMIXEL_IO_H
// Reader + writer for the CRANE-X7 Dynamixel bus.
// Runs a background thread at IO_HZ doing GroupSyncWrite(goal current) +
// GroupSyncRead(velocity, position), exactly like dob_test_unified.cpp.
#include <array>
#include <atomic>
#include <memory>
#include <mutex>
#include <thread>
#include "dynamixel_sdk.h"
#include "robot_system.h"

class dynamixel_io
{
public:
  // Drives robot->arms[arm_index] on the port / baud rate from its config.
  dynamixel_io(robot_system *robot, int arm_index) : robot_(robot), arm_index_(arm_index) {}
  ~dynamixel_io() { close(); }

  // Opens the port, puts active joints in current mode, enables torque and
  // performs one initial read. Throws std::runtime_error on failure.
  void open();
  void start();
  // Stops the I/O thread, zeroes current, disables torque, closes the port.
  void close();

  // Copy latest measurements into the arm's joints[i].data[response][x / dx].
  void read();
  // Copy the arm's joints[i].data[output][current_raw] into the shared buffer.
  void write();

  bool is_open() const { return opened_; }
  long total_cycles() const { return total_cycles_.load(); }
  long skipped_cycles() const { return skipped_cycles_.load(); }
  // Telemetry: number of successful reads, time since the last one, last comm result.
  long read_count() const { return read_count_.load(); }
  long long last_read_age_us() const;
  int last_comm_result() const { return last_comm_result_.load(); }
  // I/O cycles in which zero current was sent because no fresh command came.
  long watchdog_cycles() const { return watchdog_cycles_.load(); }

private:
  struct shared_joint_io
  {
    double theta = 0.0;
    double theta_dot = 0.0;
    int present_current_raw = 0;
    int goal_current_raw = 0;
  };

  void io_thread_func();
  void disable_all();
  arm_state &arm() { return robot_->arms[arm_index_]; }
  std::vector<joint<double>> &joints() { return robot_->arms[arm_index_].joints; }

  robot_system *robot_;
  int arm_index_;
  dynamixel::PortHandler *port_ = nullptr;
  dynamixel::PacketHandler *packet_ = nullptr;
  std::unique_ptr<dynamixel::GroupSyncRead> sync_read_;
  std::unique_ptr<dynamixel::GroupSyncWrite> sync_write_;

  std::array<shared_joint_io, crane::NUM_JOINTS> shared_{};
  std::mutex mutex_;
  std::thread thread_;
  std::atomic<bool> running_{false};
  std::atomic<long> total_cycles_{0};
  std::atomic<long> skipped_cycles_{0};
  std::atomic<long> read_count_{0};
  std::atomic<long long> last_read_time_us_{0}; // steady_clock, microseconds
  std::atomic<int> last_comm_result_{0};
  std::atomic<long long> last_write_time_us_{0}; // steady_clock, microseconds; 0 = no command yet
  std::atomic<long> watchdog_cycles_{0};
  bool opened_ = false;
};
#endif // MOTIONCONTROL_DYNAMIXEL_IO_H
