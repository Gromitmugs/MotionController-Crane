#include "system_controller.h"
#include "signal_processing.h"
#include <algorithm>
#include <chrono>
#include <fstream>
#include <iostream>
#include <thread>

using namespace crane;

#define x_res(n) robot_->joints[(n)].data[mc::response][mc::x]
#define dx_res(n) robot_->joints[(n)].data[mc::response][mc::dx]
#define x_cmd(n) robot_->joints[(n)].data[mc::command][mc::x]
#define f_out(n) robot_->joints[(n)].data[mc::output][mc::f]
#define i_out(n) robot_->joints[(n)].data[mc::output][mc::current_raw]
#define f_dis(n) robot_->joints[(n)].data[mc::response][mc::f_dis]
#define f_res(n) robot_->joints[(n)].data[mc::response][mc::f_res]
#define J_eff(n) robot_->joints[(n)].data[mc::response][mc::inertia]
#define g_term(n) robot_->joints[(n)].data[mc::response][mc::gravity]
#define dob_buf(n) robot_->joints[(n)].data[mc::response][mc::dob_integral]
#define D_n(n) robot_->joints[(n)].parameter[mc::damper]
#define g_dis(n) robot_->joints[(n)].parameter[mc::g_dis]
#define i_limit(n) robot_->joints[(n)].parameter[mc::current_limit]

void system_controller::read_sensor()
{
  io_->read();

  // Posture-dependent model, computed once per cycle
  const double th2 = x_res(JOINT2_INDEX);
  const double th3 = x_res(JOINT3_INDEX);
  const double th4 = x_res(JOINT4_INDEX);

  double g2, g3, g4;
  dyn_gravity(th2, th3, th4, g2, g3, g4);

  for (int i = 0; i < NUM_JOINTS; ++i)
  {
    double J;
    switch (i)
    {
    case JOINT1_INDEX:
      J = dyn_J1(th2, th3, th4);
      break;
    case JOINT2_INDEX:
      J = dyn_J2(th3, th4);
      break;
    case JOINT3_INDEX:
      J = dyn_J3(th4);
      break;
    default:
      J = DYN_J_FIXED[i - JOINT4_INDEX];
      break;
    }
    J_eff(i) = std::max(J, J_FLOOR);

    double g = 0.0;
    if (robot_->joints[i].has_gravity)
    {
      if (i == JOINT2_INDEX)
        g = g2;
      else if (i == JOINT3_INDEX)
        g = g3;
      else if (i == JOINT4_INDEX)
        g = g4;
    }
    g_term(i) = g;

    // Reaction torque = disturbance minus known friction and gravity
    f_res(i) = f_dis(i) - D_n(i) * dx_res(i) - g_term(i);
  }
}

void system_controller::calculate_output_command()
{
  if (robot_->is_control_mode_changed())
  {
    robot_->reset_control_step();
    robot_->update_control_mode();
    std::cout << "\n>>> control mode -> " << mc::control_mode_name(robot_->get_control_mode()) << "\n";
  }

  control_.controller[robot_->get_control_mode()](*robot_);
  update_disturbance_observer();
  convert_torque_to_current();
  robot_->increase_control_step();
}

void system_controller::update_disturbance_observer()
{
  // Runs in every mode (idle included) so the estimate is already settled
  // when a controller takes over.
  for (int i = 0; i < NUM_JOINTS; ++i)
  {
    if (!robot_->joints[i].active)
      continue;
    mc::signal<double>::disturbance_observer_zoh(
        robot_->sampling_time, g_dis(i), J_eff(i), dx_res(i), f_out(i), dob_buf(i), f_dis(i));
  }
}

void system_controller::convert_torque_to_current()
{
  for (int i = 0; i < NUM_JOINTS; ++i)
  {
    if (!robot_->joints[i].active)
    {
      i_out(i) = 0;
      continue;
    }
    const double i_q_mA = (f_out(i) / KT) * 1000.0;
    const int limit = static_cast<int>(i_limit(i));
    int raw = static_cast<int>(i_q_mA / CURRENT_UNIT_MA);
    i_out(i) = std::max(-limit, std::min(limit, raw));
  }
}

void system_controller::write_output()
{
  io_->write();
}

void system_controller::record_line()
{
  log_buffer_ << robot_->time << "," << static_cast<int>(robot_->get_control_mode());
  for (int i = 0; i < NUM_JOINTS; ++i)
  {
    log_buffer_ << "," << (x_res(i) * 180.0 / M_PI)
                << "," << (x_cmd(i) * 180.0 / M_PI)
                << "," << f_dis(i)
                << "," << f_res(i)
                << "," << (i_out(i) * CURRENT_UNIT_MA);
  }
  log_buffer_ << "\n";
}

void system_controller::print_status(double achieved_hz)
{
  std::cout << "t=" << robot_->time << "s  mode=" << mc::control_mode_name(robot_->get_control_mode())
            << "  control_hz=" << achieved_hz
            << "  io_skipped=" << io_->skipped_cycles() << "/" << io_->total_cycles() << "\n";
  for (int i = 0; i < NUM_JOINTS; ++i)
  {
    if (!robot_->joints[i].active)
      continue;
    std::cout << "  " << robot_->joints[i].name
              << ": theta=" << (x_res(i) * 180.0 / M_PI) << "deg"
              << "  cmd=" << (x_cmd(i) * 180.0 / M_PI) << "deg"
              << "  tau_dis=" << f_dis(i) << "Nm"
              << "  i_q=" << (i_out(i) * CURRENT_UNIT_MA) << "mA\n";
  }
}

void system_controller::run(const std::atomic<bool> &stop_requested)
{
  // Seed commands with the current posture
  io_->read();
  for (int i = 0; i < NUM_JOINTS; ++i)
    x_cmd(i) = x_res(i);

  const auto start_time = std::chrono::steady_clock::now();
  auto last_print_time = start_time;
  auto prev_time = start_time;
  int loop_count = 0;

  while (!stop_requested.load())
  {
    const auto loop_start = std::chrono::steady_clock::now();
    robot_->time = std::chrono::duration<double>(loop_start - start_time).count();
    double real_dt = std::chrono::duration<double>(loop_start - prev_time).count();
    prev_time = loop_start;
    robot_->sampling_time = std::max(0.0005, std::min(real_dt, 0.02));
    total_control_cycles_++;

    read_sensor();
    calculate_output_command();
    write_output();
    record_line();

    loop_count++;
    const double since_print = std::chrono::duration<double>(loop_start - last_print_time).count();
    if (since_print >= 1.0)
    {
      print_status(loop_count / since_print);
      last_print_time = loop_start;
      loop_count = 0;
    }

    // Hybrid sleep + spin for accurate period on Windows
    const double elapsed = std::chrono::duration<double>(std::chrono::steady_clock::now() - loop_start).count();
    const double sleep_time = CONTROL_DT - elapsed;
    if (sleep_time > 0.0015)
      std::this_thread::sleep_for(std::chrono::duration<double>(sleep_time - 0.0015));
    while (std::chrono::duration<double>(std::chrono::steady_clock::now() - loop_start).count() < CONTROL_DT)
    {
    }
  }
}

void system_controller::save_log(const std::string &filename)
{
  std::ofstream f(filename);
  f << "t,mode";
  for (const auto &j : robot_->joints)
    f << "," << j.name << "_theta_deg"
      << "," << j.name << "_theta_cmd_deg"
      << "," << j.name << "_tau_dis"
      << "," << j.name << "_tau_res"
      << "," << j.name << "_iq_mA";
  f << "\n"
    << log_buffer_.str();
  std::cout << "Log saved: " << filename << "\n"
            << "\n=== Reliability summary ===\n"
            << "Control loop cycles: " << total_control_cycles_ << "\n"
            << "I/O thread cycles:   " << io_->total_cycles() << "\n"
            << "I/O skipped:         " << io_->skipped_cycles() << "\n";
}
