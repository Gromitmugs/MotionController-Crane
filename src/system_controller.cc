#include "system_controller.h"
#include "signal_processing.h"
#include <algorithm>
#include <chrono>
#include <ctime>
#include <filesystem>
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
  io_age_us_ = io_->last_read_age_us();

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
    notify(std::string("mode -> ") + mc::control_mode_name(robot_->get_control_mode()));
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
    robot_->joints[i].data[mc::output][mc::current_unclipped] = raw;
    i_out(i) = std::max(-limit, std::min(limit, raw));
  }
}

void system_controller::write_output()
{
  io_->write();
}

void system_controller::notify(const std::string &msg)
{
  if (telemetry_)
    telemetry_->event(robot_->time, msg); // printed by the telemetry writer thread
}

void system_controller::write_header(std::ostream &os)
{
  os << "t,mode";
  for (const auto &j : robot_->joints)
    os << "," << j.name << "_theta_deg"
       << "," << j.name << "_theta_cmd_deg"
       << "," << j.name << "_tau_dis"
       << "," << j.name << "_tau_res"
       << "," << j.name << "_iq_mA";
  os << "\n";
}

void system_controller::write_line(std::ostream &os)
{
  os << robot_->time << "," << static_cast<int>(robot_->get_control_mode());
  for (int i = 0; i < NUM_JOINTS; ++i)
  {
    os << "," << (x_res(i) * 180.0 / M_PI)
       << "," << (x_cmd(i) * 180.0 / M_PI)
       << "," << f_dis(i)
       << "," << f_res(i)
       << "," << (i_out(i) * CURRENT_UNIT_MA);
  }
  os << "\n";
}

void system_controller::record_line()
{
  write_line(log_buffer_);
}

void system_controller::record_motion()
{
  int state = robot_->record_mode_state.load();
  if (state == mc::record_requesting)
  {
    std::time_t now = std::time(nullptr);
    char stamp[64];
    std::strftime(stamp, sizeof(stamp), "%Y-%m-%d_%H-%M-%S", std::localtime(&now));
    const std::filesystem::path dir = std::filesystem::path(MC_PROJECT_DIR) / "record";
    std::error_code ec;
    std::filesystem::create_directories(dir, ec);
    record_filename_ = (dir / (std::string(stamp) + ".csv")).string();
    record_file_.open(record_filename_);
    if (!record_file_)
    {
      notify("record: failed to open " + record_filename_);
      robot_->record_mode_state.compare_exchange_strong(state, mc::not_record);
      return;
    }
    write_header(record_file_);
    notify("recording -> " + record_filename_);
    // Only move on if the GUI hasn't asked to stop in the meantime.
    robot_->record_mode_state.compare_exchange_strong(state, mc::recording);
  }
  else if (state == mc::record_stop_requesting)
  {
    if (record_file_.is_open())
    {
      record_file_.close();
      notify("record saved: " + record_filename_);
    }
    robot_->record_mode_state.compare_exchange_strong(state, mc::not_record);
  }
  else if (state == mc::recording && record_file_.is_open())
  {
    write_line(record_file_);
  }
}

// Never called from the control thread: console output can block for seconds
// on Windows, and the loop must not stop. (Values are read without a lock,
// like the GUI -- fine for display.)
void system_controller::print_status()
{
  const long cycles = total_control_cycles_.load();
  const auto now = std::chrono::steady_clock::now();
  const double secs = std::chrono::duration<double>(now - status_prev_time_).count();
  const double achieved_hz = status_prev_cycles_ >= 0 && secs > 0 ? (cycles - status_prev_cycles_) / secs : 0.0;
  status_prev_cycles_ = cycles;
  status_prev_time_ = now;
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
  // The robot is already set up (torque on) by dynamixel_io::open() in main.
  // The program starts in idle: zero current is sent until a controller is
  // selected. Seed commands with the current posture.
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

    const auto t_read = std::chrono::steady_clock::now();
    read_sensor();
    const auto t_compute = std::chrono::steady_clock::now();
    calculate_output_command();
    const auto t_write = std::chrono::steady_clock::now();
    write_output();
    const auto t_end = std::chrono::steady_clock::now();
    record_line();
    record_motion();
    log_telemetry(std::chrono::duration_cast<std::chrono::microseconds>(t_end - t_read).count(), real_dt);

    // Timing for the GUI (the three tasks share one loop, so one period)
    using us = std::chrono::microseconds;
    const long long period_us = static_cast<long long>(real_dt * 1e6);
    robot_->task_takt_times[mc::thread::read_sensor].store(std::chrono::duration_cast<us>(t_compute - t_read).count());
    robot_->task_takt_times[mc::thread::compute_engine].store(std::chrono::duration_cast<us>(t_write - t_compute).count());
    robot_->task_takt_times[mc::thread::write_output].store(std::chrono::duration_cast<us>(t_end - t_write).count());
    for (int k : {mc::thread::read_sensor, mc::thread::compute_engine, mc::thread::write_output})
      robot_->timer_sampling_times[k].store(period_us);

    loop_count++;
    const double since_print = std::chrono::duration<double>(loop_start - last_print_time).count();
    if (since_print >= 1.0) // status itself is printed by another thread (print_status)
    {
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

// ---------------------------------------------------------------- telemetry
// Event thresholds (events.log). A condition is reported when it starts and
// when it clears, not every cycle.
static constexpr double EV_TRACK_ERR_DEG = 10.0;    // |x_cmd - x| in position_control
static constexpr double EV_TRACK_CLEAR_DEG = 3.0;
static constexpr double EV_FAST_RAD_S = 3.0;        // |dx|
static constexpr double EV_FAST_CLEAR_RAD_S = 1.0;
static constexpr double EV_LATE_DT_FACTOR = 2.0;    // cycle period > 2 x CONTROL_DT
static constexpr long long EV_IO_STALE_US = 10000;  // newest reading older than 10 ms

void system_controller::log_telemetry(long long exec_us, double real_dt)
{
  if (!telemetry_)
    return;
  const double t = robot_->time;
  const bool holding = robot_->get_control_mode() != mc::idle;
  char msg[256];

  telemetry_sample s;
  s.t = t;
  s.dt = robot_->sampling_time;
  s.mode = robot_->get_control_mode();
  s.step = robot_->step();
  s.exec_us = exec_us;
  s.io_age_us = io_age_us_;
  s.io_reads = io_->read_count();
  s.io_skipped = io_->skipped_cycles();
  s.io_comm = io_->last_comm_result();
  s.io_watchdog = io_->watchdog_cycles();

  for (int i = 0; i < NUM_JOINTS; ++i)
  {
    auto &jd = robot_->joints[i];
    auto &tj = s.joint[i];
    tj.x = x_res(i);
    tj.dx = dx_res(i);
    tj.x_cmd = x_cmd(i);
    tj.f_ref = jd.data[mc::reference][mc::f];
    tj.f_out = f_out(i);
    tj.f_dis = f_dis(i);
    tj.f_res = f_res(i);
    tj.inertia = J_eff(i);
    tj.gravity = g_term(i);
    tj.i_unclipped_mA = jd.data[mc::output][mc::current_unclipped] * CURRENT_UNIT_MA;
    tj.i_cmd_mA = i_out(i) * CURRENT_UNIT_MA;
    tj.i_present_mA = jd.data[mc::response][mc::current_present] * CURRENT_UNIT_MA;

    if (!jd.active)
      continue;
    auto &ev = joint_events_[i];

    // Current clip: the DOB still integrates the unclipped torque, so a long
    // saturation can wind the estimate up.
    const bool sat = std::abs(jd.data[mc::output][mc::current_unclipped]) > i_limit(i);
    if (sat && !ev.saturated)
    {
      ev.saturated = true;
      ev.sat_start = t;
      ev.sat_peak_mA = 0.0;
      std::snprintf(msg, sizeof(msg), "%s current SATURATED: asked %.0f mA, limit %.0f mA (f_out=%.3f Nm, f_dis=%.3f Nm)",
                    jd.name.c_str(), tj.i_unclipped_mA, i_limit(i) * CURRENT_UNIT_MA, tj.f_out, tj.f_dis);
      telemetry_->event(t, msg);
    }
    if (sat)
      ev.sat_peak_mA = std::max(ev.sat_peak_mA, std::abs(tj.i_unclipped_mA));
    if (!sat && ev.saturated)
    {
      ev.saturated = false;
      std::snprintf(msg, sizeof(msg), "%s saturation ended after %.0f ms (peak asked %.0f mA)",
                    jd.name.c_str(), (t - ev.sat_start) * 1e3, ev.sat_peak_mA);
      telemetry_->event(t, msg);
    }

    const double err_deg = std::abs(tj.x_cmd - tj.x) * 180.0 / M_PI;
    if (holding && !ev.tracking && err_deg > EV_TRACK_ERR_DEG)
    {
      ev.tracking = true;
      std::snprintf(msg, sizeof(msg), "%s tracking error %.1f deg (x=%.1f, cmd=%.1f deg, i_cmd=%.0f mA)",
                    jd.name.c_str(), err_deg, tj.x * 180.0 / M_PI, tj.x_cmd * 180.0 / M_PI, tj.i_cmd_mA);
      telemetry_->event(t, msg);
    }
    else if (ev.tracking && (!holding || err_deg < EV_TRACK_CLEAR_DEG))
    {
      ev.tracking = false;
      std::snprintf(msg, sizeof(msg), "%s tracking error back under %.0f deg", jd.name.c_str(), EV_TRACK_CLEAR_DEG);
      telemetry_->event(t, msg);
    }

    if (holding && !ev.fast && std::abs(tj.dx) > EV_FAST_RAD_S)
    {
      ev.fast = true;
      std::snprintf(msg, sizeof(msg), "%s fast motion %.2f rad/s (f_out=%.3f Nm, i_cmd=%.0f mA)",
                    jd.name.c_str(), tj.dx, tj.f_out, tj.i_cmd_mA);
      telemetry_->event(t, msg);
    }
    else if (ev.fast && std::abs(tj.dx) < EV_FAST_CLEAR_RAD_S)
    {
      ev.fast = false;
    }
  }

  // A long stall is reported right away; the I/O watchdog sends zero current
  // while the loop is stalled.
  if (real_dt > 0.05)
  {
    std::snprintf(msg, sizeof(msg), "control loop STALLED for %.0f ms", real_dt * 1e3);
    telemetry_->event(t, msg);
  }
  const long trips = io_->watchdog_cycles();
  if (trips != last_watchdog_cycles_)
  {
    std::snprintf(msg, sizeof(msg), "I/O watchdog: no new command for > %.0f ms, sent ZERO current for %ld I/O cycles",
                  IO_WATCHDOG_S * 1e3, trips - last_watchdog_cycles_);
    telemetry_->event(t, msg);
    last_watchdog_cycles_ = trips;
  }

  // Timing / I/O, summarised once per second so jitter doesn't flood the log
  if (real_dt > EV_LATE_DT_FACTOR * CONTROL_DT)
  {
    late_cycles_++;
    max_late_dt_ = std::max(max_late_dt_, real_dt);
  }
  const bool stale = io_age_us_ > EV_IO_STALE_US;
  if (stale && !io_stale_)
  {
    std::snprintf(msg, sizeof(msg), "Dynamixel data STALE: newest reading is %.1f ms old (last comm result %d)",
                  io_age_us_ / 1e3, s.io_comm);
    telemetry_->event(t, msg);
  }
  else if (!stale && io_stale_)
  {
    telemetry_->event(t, "Dynamixel data fresh again");
  }
  io_stale_ = stale;

  if (t - last_summary_t_ >= 1.0)
  {
    if (late_cycles_ > 0)
    {
      std::snprintf(msg, sizeof(msg), "%ld late control cycles in the last second (longest %.1f ms)",
                    late_cycles_, max_late_dt_ * 1e3);
      telemetry_->event(t, msg);
    }
    const long skipped = io_->skipped_cycles();
    if (skipped != last_io_skipped_)
    {
      std::snprintf(msg, sizeof(msg), "%ld failed Dynamixel reads in the last second (last comm result %d)",
                    skipped - last_io_skipped_, s.io_comm);
      telemetry_->event(t, msg);
    }
    last_io_skipped_ = skipped;
    late_cycles_ = 0;
    max_late_dt_ = 0.0;
    last_summary_t_ = t;
  }

  telemetry_->push(s);
}

void system_controller::save_log(const std::string &filename)
{
  if (record_file_.is_open())
  {
    record_file_.close();
    std::cout << "Record saved: " << record_filename_ << "\n";
  }
  std::ofstream f(filename);
  write_header(f);
  f << log_buffer_.str();
  std::cout << "Log saved: " << filename << "\n"
            << "\n=== Reliability summary ===\n"
            << "Control loop cycles: " << total_control_cycles_ << "\n"
            << "I/O thread cycles:   " << io_->total_cycles() << "\n"
            << "I/O skipped:         " << io_->skipped_cycles() << "\n";
}
