#ifndef MOTIONCONTROL_SYSTEM_CONTROLLER_H
#define MOTIONCONTROL_SYSTEM_CONTROLLER_H
#include <atomic>
#include <sstream>
#include <string>
#include "controller.h"
#include "dynamixel_io.h"
#include "robot_system.h"

class system_controller
{
public:
  system_controller(robot_system *robot, dynamixel_io *io) : robot_(robot), io_(io) {}

  // Control loop at CONTROL_HZ until stop_requested becomes true.
  void run(const std::atomic<bool> &stop_requested);

  // Writes the CSV log collected during run().
  void save_log(const std::string &filename);

private:
  // compute_engine sub-steps, called in this order every cycle
  void read_sensor();              // measurements + posture-dependent model terms
  void calculate_output_command(); // mode handling + controller + DOB + current conversion
  void write_output();             // push goal currents to the I/O thread

  void update_disturbance_observer();
  void convert_torque_to_current();
  void record_line();
  void print_status(double achieved_hz);

  robot_system *robot_;
  dynamixel_io *io_;
  mc::control control_;
  std::ostringstream log_buffer_;
  long total_control_cycles_ = 0;
};
#endif // MOTIONCONTROL_SYSTEM_CONTROLLER_H
