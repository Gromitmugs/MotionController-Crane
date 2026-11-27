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

// The macros act on `jts`, the joints of the arm being computed
// (auto &jts = robot_->arms[a].joints;).
#define x_res(n) jts[(n)].data[mc::response][mc::x]
#define dx_res(n) jts[(n)].data[mc::response][mc::dx]
#define x_cmd(n) jts[(n)].data[mc::command][mc::x]
#define f_out(n) jts[(n)].data[mc::output][mc::f]
#define i_out(n) jts[(n)].data[mc::output][mc::current_raw]
#define f_dis(n) jts[(n)].data[mc::response][mc::f_dis]
#define f_res(n) jts[(n)].data[mc::response][mc::f_res]
#define J_eff(n) jts[(n)].data[mc::response][mc::inertia]
#define g_term(n) jts[(n)].data[mc::response][mc::gravity]
#define dob_buf(n) jts[(n)].data[mc::response][mc::dob_integral]
#define D_n(n) jts[(n)].parameter[mc::damper]
#define J_n(n) jts[(n)].parameter[mc::nominal_inertia]
#define g_dis(n) jts[(n)].parameter[mc::g_dis]
#define i_limit(n) jts[(n)].parameter[mc::current_limit]

void system_controller::read_sensor()
{
  for (size_t a = 0; a < robot_->arms.size(); ++a)
  {
    if (!active(a))
      continue;
    ios_[a]->read();
    arm_events_[a].io_age_us = ios_[a]->last_read_age_us();
    auto &jts = robot_->arms[a].joints;
    const dynamics_model &model = robot_->arms[a].cfg.dynamics;

    // Posture-dependent model, computed once per cycle
    const double th2 = x_res(JOINT2_INDEX);
    const double th3 = x_res(JOINT3_INDEX);
    const double th4 = x_res(JOINT4_INDEX);

    double g2, g3, g4;
    dyn_gravity(model, th2, th3, th4, g2, g3, g4);

    for (int i = 0; i < NUM_JOINTS; ++i)
    {
      double J = J_n(i);
      if (jts[i].inertia_from_model) // only Joint1..Joint3 (checked when the config is read)
      {
        if (i == JOINT1_INDEX)
          J = dyn_J1(model, th2, th3, th4);
        else if (i == JOINT2_INDEX)
          J = dyn_J2(model, th3, th4);
        else
          J = dyn_J3(model, th4);
      }
      J_eff(i) = std::max(J, model.J_floor);

      double g = 0.0;
      if (jts[i].has_gravity) // only Joint2..Joint4 (checked when the config is read)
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
  for (size_t a = 0; a < robot_->arms.size(); ++a)
  {
    if (!active(a))
      continue;
    auto &jts = robot_->arms[a].joints;
    for (int i = 0; i < NUM_JOINTS; ++i)
    {
      if (!jts[i].active)
        continue;
      mc::signal<double>::disturbance_observer_zoh(
          robot_->sampling_time, g_dis(i), J_eff(i), dx_res(i), f_out(i), dob_buf(i), f_dis(i));
    }
  }
}

void system_controller::convert_torque_to_current()
{
  for (size_t a = 0; a < robot_->arms.size(); ++a)
  {
    auto &jts = robot_->arms[a].joints;
    for (int i = 0; i < NUM_JOINTS; ++i)
    {
      if (!active(a) || !jts[i].active)
      {
        i_out(i) = 0;
        continue;
      }
      const double i_q_mA = (f_out(i) / KT) * 1000.0;
      const int limit = static_cast<int>(i_limit(i));
      int raw = static_cast<int>(i_q_mA / CURRENT_UNIT_MA);
      jts[i].data[mc::output][mc::current_unclipped] = raw;
      i_out(i) = std::max(-limit, std::min(limit, raw));
    }
  }
}

void system_controller::write_output()
{
  for (size_t a = 0; a < robot_->arms.size(); ++a)
    if (active(a))
      ios_[a]->write();
}

void system_controller::notify(const std::string &msg)
{
  if (telemetry_)
    telemetry_->event(robot_->time, msg); // printed by the telemetry writer thread
}

void system_controller::write_header(std::ostream &os)
{
  os << "t,mode";
  for (size_t a = 0; a < robot_->arms.size(); ++a)
  {
    if (!active(a))
      continue;
    const std::string &arm = robot_->arms[a].name();
    for (const auto &j : robot_->arms[a].joints)
      os << "," << arm << "_" << j.name << "_theta_deg"
         << "," << arm << "_" << j.name << "_theta_cmd_deg"
         << "," << arm << "_" << j.name << "_tau_dis"
         << "," << arm << "_" << j.name << "_tau_res"
         << "," << arm << "_" << j.name << "_iq_mA";
  }
  os << "\n";
}

void system_controller::write_line(std::ostream &os)
{
  os << robot_->time << "," << static_cast<int>(robot_->get_control_mode());
  for (size_t a = 0; a < robot_->arms.size(); ++a)
  {
    if (!active(a))
      continue;
    auto &jts = robot_->arms[a].joints;
    for (int i = 0; i < NUM_JOINTS; ++i)
    {
      os << "," << (x_res(i) * 180.0 / M_PI)
         << "," << (x_cmd(i) * 180.0 / M_PI)
         << "," << f_dis(i)
         << "," << f_res(i)
         << "," << (i_out(i) * CURRENT_UNIT_MA);
    }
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
            << "  control_hz=" << achieved_hz << "\n";
  for (size_t a = 0; a < robot_->arms.size(); ++a)
  {
    if (!active(a))
      continue;
    auto &jts = robot_->arms[a].joints;
    std::cout << " " << robot_->arms[a].name() << "  io_skipped=" << ios_[a]->skipped_cycles() << "/"
              << ios_[a]->total_cycles() << "\n";
    for (int i = 0; i < NUM_JOINTS; ++i)
    {
      if (!jts[i].active)
        continue;
      std::cout << "  " << jts[i].name
                << ": theta=" << (x_res(i) * 180.0 / M_PI) << "deg"
                << "  cmd=" << (x_cmd(i) * 180.0 / M_PI) << "deg"
                << "  tau_dis=" << f_dis(i) << "Nm"
                << "  i_q=" << (i_out(i) * CURRENT_UNIT_MA) << "mA\n";
    }
  }
}

void system_controller::run(const std::atomic<bool> &stop_requested)
{
  // The arms are already set up (torque on) by dynamixel_io::open() in main.
  // The program starts in idle: zero current is sent until a controller is
  // selected. Seed commands with the current posture.
  for (size_t a = 0; a < robot_->arms.size(); ++a)
  {
    if (!active(a))
      continue;
    ios_[a]->read();
    auto &jts = robot_->arms[a].joints;
    for (int i = 0; i < NUM_JOINTS; ++i)
      x_cmd(i) = x_res(i);
  }

  const auto start_time = std::chrono::steady_clock::now();
  auto prev_time = start_time;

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
static constexpr double EV_TRACK_ERR_DEG = 10.0;    // |x_cmd - x| on a held arm
static constexpr double EV_TRACK_CLEAR_DEG = 3.0;
static constexpr double EV_FAST_RAD_S = 3.0;        // |dx| on a held arm
static constexpr double EV_FAST_CLEAR_RAD_S = 1.0;
static constexpr double EV_LATE_DT_FACTOR = 2.0;    // cycle period > 2 x CONTROL_DT
static constexpr long long EV_IO_STALE_US = 10000;  // newest reading older than 10 ms

void system_controller::log_telemetry(long long exec_us, double real_dt)
{
  if (!telemetry_)
    return;
  const double t = robot_->time;
  const int mode = robot_->get_control_mode();
  char msg[256];

  telemetry_sample s{};
  s.t = t;
  s.dt = robot_->sampling_time;
  s.mode = mode;
  s.step = robot_->step();
  s.exec_us = exec_us;

  for (size_t a = 0; a < robot_->arms.size() && a < static_cast<size_t>(MAX_ARMS); ++a)
  {
    if (!active(a))
      continue;
    auto &jts = robot_->arms[a].joints;
    const std::string &arm = robot_->arms[a].name();
    auto &io = *ios_[a];
    auto &ae = arm_events_[a];
    auto &ta = s.arm[a];
    // Only arm1 is held in arm1_position_control; tracking/speed events are
    // meaningful only for a held arm.
    const bool holding = (mode == mc::arm1_position_control && a == 0);

    ta.io_age_us = ae.io_age_us;
    ta.io_reads = io.read_count();
    ta.io_skipped = io.skipped_cycles();
    ta.io_comm = io.last_comm_result();
    ta.io_watchdog = io.watchdog_cycles();

    for (int i = 0; i < NUM_JOINTS; ++i)
    {
      auto &jd = jts[i];
      auto &tj = ta.joint[i];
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
      auto &ev = ae.joints[i];

      // Current clip: the DOB still integrates the unclipped torque, so a long
      // saturation can wind the estimate up.
      const bool sat = std::abs(jd.data[mc::output][mc::current_unclipped]) > i_limit(i);
      if (sat && !ev.saturated)
      {
        ev.saturated = true;
        ev.sat_start = t;
        ev.sat_peak_mA = 0.0;
        std::snprintf(msg, sizeof(msg), "%s %s current SATURATED: asked %.0f mA, limit %.0f mA (f_out=%.3f Nm, f_dis=%.3f Nm)",
                      arm.c_str(), jd.name.c_str(), tj.i_unclipped_mA, i_limit(i) * CURRENT_UNIT_MA, tj.f_out, tj.f_dis);
        telemetry_->event(t, msg);
      }
      if (sat)
        ev.sat_peak_mA = std::max(ev.sat_peak_mA, std::abs(tj.i_unclipped_mA));
      if (!sat && ev.saturated)
      {
        ev.saturated = false;
        std::snprintf(msg, sizeof(msg), "%s %s saturation ended after %.0f ms (peak asked %.0f mA)",
                      arm.c_str(), jd.name.c_str(), (t - ev.sat_start) * 1e3, ev.sat_peak_mA);
        telemetry_->event(t, msg);
      }

      const double err_deg = std::abs(tj.x_cmd - tj.x) * 180.0 / M_PI;
      if (holding && !ev.tracking && err_deg > EV_TRACK_ERR_DEG)
      {
        ev.tracking = true;
        std::snprintf(msg, sizeof(msg), "%s %s tracking error %.1f deg (x=%.1f, cmd=%.1f deg, i_cmd=%.0f mA)",
                      arm.c_str(), jd.name.c_str(), err_deg, tj.x * 180.0 / M_PI, tj.x_cmd * 180.0 / M_PI, tj.i_cmd_mA);
        telemetry_->event(t, msg);
      }
      else if (ev.tracking && (!holding || err_deg < EV_TRACK_CLEAR_DEG))
      {
        ev.tracking = false;
        std::snprintf(msg, sizeof(msg), "%s %s tracking error back under %.0f deg", arm.c_str(), jd.name.c_str(),
                      EV_TRACK_CLEAR_DEG);
        telemetry_->event(t, msg);
      }

      if (holding && !ev.fast && std::abs(tj.dx) > EV_FAST_RAD_S)
      {
        ev.fast = true;
        std::snprintf(msg, sizeof(msg), "%s %s fast motion %.2f rad/s (f_out=%.3f Nm, i_cmd=%.0f mA)",
                      arm.c_str(), jd.name.c_str(), tj.dx, tj.f_out, tj.i_cmd_mA);
        telemetry_->event(t, msg);
      }
      else if (ev.fast && std::abs(tj.dx) < EV_FAST_CLEAR_RAD_S)
      {
        ev.fast = false;
      }
    }

    // The I/O watchdog sends zero current while the control loop is stalled.
    if (ta.io_watchdog != ae.last_watchdog_cycles)
    {
      std::snprintf(msg, sizeof(msg), "%s I/O watchdog: no new command for > %.0f ms, sent ZERO current for %ld I/O cycles",
                    arm.c_str(), IO_WATCHDOG_S * 1e3, ta.io_watchdog - ae.last_watchdog_cycles);
      telemetry_->event(t, msg);
      ae.last_watchdog_cycles = ta.io_watchdog;
    }

    const bool stale = ae.io_age_us > EV_IO_STALE_US;
    if (stale && !ae.io_stale)
    {
      std::snprintf(msg, sizeof(msg), "%s Dynamixel data STALE: newest reading is %.1f ms old (last comm result %d)",
                    arm.c_str(), ae.io_age_us / 1e3, ta.io_comm);
      telemetry_->event(t, msg);
    }
    else if (!stale && ae.io_stale)
    {
      telemetry_->event(t, arm + " Dynamixel data fresh again");
    }
    ae.io_stale = stale;
  }

  // A long stall is reported right away.
  if (real_dt > 0.05)
  {
    std::snprintf(msg, sizeof(msg), "control loop STALLED for %.0f ms", real_dt * 1e3);
    telemetry_->event(t, msg);
  }

  // Timing / I/O, summarised once per second so jitter doesn't flood the log
  if (real_dt > EV_LATE_DT_FACTOR * CONTROL_DT)
  {
    late_cycles_++;
    max_late_dt_ = std::max(max_late_dt_, real_dt);
  }
  if (t - last_summary_t_ >= 1.0)
  {
    if (late_cycles_ > 0)
    {
      std::snprintf(msg, sizeof(msg), "%ld late control cycles in the last second (longest %.1f ms)",
                    late_cycles_, max_late_dt_ * 1e3);
      telemetry_->event(t, msg);
    }
    for (size_t a = 0; a < robot_->arms.size() && a < static_cast<size_t>(MAX_ARMS); ++a)
    {
      if (!active(a))
        continue;
      auto &ae = arm_events_[a];
      const long skipped = ios_[a]->skipped_cycles();
      if (skipped != ae.last_io_skipped)
      {
        std::snprintf(msg, sizeof(msg), "%s %ld failed Dynamixel reads in the last second (last comm result %d)",
                      robot_->arms[a].name().c_str(), skipped - ae.last_io_skipped, s.arm[a].io_comm);
        telemetry_->event(t, msg);
      }
      ae.last_io_skipped = skipped;
    }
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
            << "Control loop cycles: " << total_control_cycles_ << "\n";
  for (size_t a = 0; a < robot_->arms.size(); ++a)
    if (active(a))
      std::cout << robot_->arms[a].name() << " I/O cycles: " << ios_[a]->total_cycles()
                << ", skipped: " << ios_[a]->skipped_cycles() << "\n";
}
