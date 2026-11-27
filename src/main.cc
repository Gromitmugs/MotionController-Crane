#include <atomic>
#include <chrono>
#include <csignal>
#include <iostream>
#include <thread>

#include "dynamixel_io.h"
#include "gui.h"
#include "platform.h"
#include "robot_system.h"
#include "system_controller.h"
#include "telemetry.h"
#include <memory>
#include <sstream>
#include <vector>

// Start-up: read config/arm1.json and arm2.json, connect every enabled arm
// (current-control mode, torque on) -- then idle, which sends zero current
// (the arms are limp). Selecting arm1_position_control reads arm1's current
// posture and holds it. Selecting idle again goes back to zero current.

static std::atomic<bool> g_stop_requested{false};
static void signal_handler(int) { g_stop_requested.store(true); }

// Settings at the top of events.log, so each run's telemetry says what it ran with.
static void write_settings(telemetry &tel, const std::vector<arm_config> &arms)
{
  using namespace crane;
  std::ostringstream os;
  os << "# CRANE-X7 telemetry\n"
     << "# control " << CONTROL_HZ << " Hz, I/O " << IO_HZ << " Hz, Kt=" << KT << " Nm/A"
     << " (Kp_eff = J/2*kp, Kd_eff = J/2*kd, Kf_eff = kf/2)";
  tel.note(os.str());
  for (const auto &arm : arms)
  {
    std::ostringstream a;
    a << "# " << arm.name << ": " << (arm.enabled ? "enabled" : "DISABLED") << ", " << arm.bilateral_role
      << ", port " << arm.port << " @ " << arm.baudrate << " (" << arm.file << ")\n"
      << "#   model m2=" << arm.dynamics.m2 << " m3=" << arm.dynamics.m3 << " m4=" << arm.dynamics.m4
      << " c2=" << arm.dynamics.c2 << " c3=" << arm.dynamics.c3 << " c4=" << arm.dynamics.c4
      << " l2=" << arm.dynamics.l2 << " l3=" << arm.dynamics.l3 << " Ix2=" << arm.dynamics.Ix2
      << " Ix3=" << arm.dynamics.Ix3 << " Iy2=" << arm.dynamics.Iy2 << " J_floor=" << arm.dynamics.J_floor << "\n"
      << "#   joint  id  active  inertia  gravity  D  DOB_cutoff  kp  kd  kf  current_limit[mA]";
    tel.note(a.str());
    if (!arm.enabled)
      continue;
    for (int i = 0; i < NUM_JOINTS; ++i)
    {
      const auto &j = arm.joints[i];
      std::ostringstream l;
      l << "#   " << JOINT_NAMES[i] << "  " << (int)j.id << "  " << j.active << "  "
        << (j.inertia_from_model ? std::string("model") : std::to_string(j.inertia)) << "  " << j.gravity << "  "
        << j.friction_D << "  " << j.dob_cutoff << "  " << j.kp << "  " << j.kd << "  " << j.kf << "  "
        << j.current_limit_mA;
      tel.note(l.str());
    }
  }
  tel.note("# events:");
}

static void print_mode_keys()
{
  std::cout << "\nKeys (terminal):";
  for (int m = 0; m < mc::control_mode_size; ++m)
    std::cout << "  [" << m << "] " << mc::control_mode_name(m);
  std::cout << "  [q] quit\n\n";
}

// Terminal keys, in addition to the GUI buttons.
static void keyboard_thread_func(robot_system *robot)
{
  platform::keyboard kb; // restores the terminal when this thread exits
  while (!g_stop_requested.load())
  {
    int c = kb.poll();
    if (c >= 0)
    {
      if (c == 'q' || c == 'Q' || c == 27)
        g_stop_requested.store(true);
      else if (c >= '0' && c < '0' + mc::control_mode_size)
        robot->control_mode_request.store(c - '0');
      else if (c != '\r' && c != '\n')
        print_mode_keys();
    }
    std::this_thread::sleep_for(std::chrono::milliseconds(20));
  }
}

// Console status once per second. Kept out of the control thread: writing to
// the console can block for seconds on Windows, which froze the control loop
// (and left the last current applied) in earlier versions.
static void status_thread_func(system_controller *motion_control_system)
{
  auto next = std::chrono::steady_clock::now();
  while (!g_stop_requested.load())
  {
    next += std::chrono::seconds(1);
    while (!g_stop_requested.load() && std::chrono::steady_clock::now() < next)
      std::this_thread::sleep_for(std::chrono::milliseconds(50));
    if (!g_stop_requested.load())
      motion_control_system->print_status();
  }
}

static void control_thread_func(system_controller *motion_control_system)
{
  platform::set_current_thread_priority(platform::thread_role::control);
  try
  {
    motion_control_system->run(g_stop_requested);
  }
  catch (const std::exception &e)
  {
    std::cerr << "Control loop error: " << e.what() << "\n";
  }
  g_stop_requested.store(true); // closes the GUI too
}

int main()
{
  std::signal(SIGINT, signal_handler);
  std::signal(SIGTERM, signal_handler);
  platform::timer_begin();

  std::vector<arm_config> configs;
  try
  {
    configs = load_arm_configs(MC_CONFIG_DIR);
  }
  catch (const std::exception &e)
  {
    std::cerr << "Config error: " << e.what() << "\n";
    platform::timer_end();
    return 1;
  }

  int ret = 0;
  robot_system robot(configs);
  // One Dynamixel bus (port + I/O thread) per enabled arm; ios[a] drives robot.arms[a].
  std::vector<std::unique_ptr<dynamixel_io>> io_owner;
  std::vector<dynamixel_io *> ios(robot.arms.size(), nullptr);
  std::vector<std::string> log_names(robot.arms.size());
  for (size_t a = 0; a < robot.arms.size(); ++a)
  {
    if (!robot.arms[a].enabled())
    {
      std::cout << robot.arms[a].name() << ": disabled in " << robot.arms[a].cfg.file << "\n";
      continue;
    }
    io_owner.push_back(std::make_unique<dynamixel_io>(&robot, static_cast<int>(a)));
    ios[a] = io_owner.back().get();
    log_names[a] = robot.arms[a].name();
  }
  auto close_all = [&]()
  {
    for (auto &io : io_owner)
      io->close();
  };

  telemetry tel; // always on: telemetry/<date>_<time>/
  if (tel.start(std::string(MC_PROJECT_DIR) + "/telemetry", log_names))
    write_settings(tel, configs);

  try
  {
    for (size_t a = 0; a < robot.arms.size(); ++a)
    {
      if (!ios[a])
        continue;
      const int latency = platform::serial_latency_timer_ms(robot.arms[a].cfg.port);
      if (latency > 1)
      {
        const std::string warn = robot.arms[a].name() + ": USB latency timer of " + robot.arms[a].cfg.port + " is " +
                                 std::to_string(latency) + " ms -- set it to 1 ms (see README), or replies arrive late";
        std::cerr << "[warning] " << warn << "\n";
        tel.event(0.0, warn);
      }
      ios[a]->open(); // current-control mode, torque on, zero goal current
    }
    system_controller motion_control_system(&robot, ios);
    motion_control_system.set_telemetry(&tel);
    gui mc_gui("main window");

    std::cout << "\nI/O thread " << crane::IO_HZ << "Hz, control loop " << crane::CONTROL_HZ << "Hz.";
    std::cout << "\nTorque on, idle (zero current). Click arm1_position_control to hold arm1's current posture.";
    print_mode_keys();

    for (auto &io : io_owner)
      io->start();
    std::thread keyboard_thread(keyboard_thread_func, &robot);
    std::thread control_thread(control_thread_func, &motion_control_system);
    std::thread status_thread(status_thread_func, &motion_control_system);

    // GUI on the main thread (GLFW needs that). Returns when the window is
    // closed or the program is stopped another way.
    mc_gui.bind_robot_system_ptr(&robot);
    mc_gui.register_widget("button", mc::widget::buttons, true);
    mc_gui.register_widget("display_robot", mc::widget::display_robot, true);
    mc_gui.register_widget("control_mode_selection", mc::widget::control_mode_selection, true);
    mc_gui.register_widget("record_mode_selection", mc::widget::record_mode_selection, true);
    mc_gui.register_widget("plot_state", mc::widget::plot_state, true);
    if (mc_gui.draw(&g_stop_requested) == gui::SUCCEESS)
    {
      std::cout << "gui is successfully finished" << std::endl;
    }
    else
    {
      std::cerr << "gui process is failed -- continuing with terminal keys only\n";
      while (!g_stop_requested.load())
        std::this_thread::sleep_for(std::chrono::milliseconds(50));
    }

    g_stop_requested.store(true);
    control_thread.join();
    status_thread.join();
    keyboard_thread.join();

    std::cout << "\nStopping...\n";
    close_all();
    motion_control_system.save_log("crane_motion_log.csv");
  }
  catch (const std::exception &e)
  {
    std::cerr << "Error: " << e.what() << "\n";
    tel.event(0.0, std::string("start-up error: ") + e.what());
    g_stop_requested.store(true);
    close_all();
    ret = 1;
  }

  tel.stop();
  platform::timer_end();
  return ret;
}
