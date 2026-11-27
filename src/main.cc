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
#include <sstream>

// Start-up: connect, current-control mode, torque on -- then idle, which sends
// zero current (the arm is limp). Selecting position_control reads the
// current posture and holds it. Selecting idle again goes back to zero current.

static std::atomic<bool> g_stop_requested{false};
static void signal_handler(int) { g_stop_requested.store(true); }

// Settings at the top of events.log, so each run's telemetry says what it ran with.
static void write_settings(telemetry &tel)
{
  using namespace crane;
  std::ostringstream os;
  os << "# CRANE-X7 telemetry\n"
     << "# control " << CONTROL_HZ << " Hz, I/O " << IO_HZ << " Hz, port " << DEVICENAME << " @ " << BAUDRATE << "\n"
     << "# gains Kp=" << DYN_KP_RAW << " Kd=" << DYN_KD_RAW << " Kf=" << DYN_KF_RAW
     << " (Kp_eff = J/2*Kp, Kd_eff = J/2*Kd, Kf_eff = 0.5*Kf), J_floor=" << J_FLOOR << ", Kt=" << KT << " Nm/A\n"
     << "# joint  id  active  gravity  DOB_cutoff[rad/s]  D  current_clip[mA]";
  tel.note(os.str());
  for (int i = 0; i < NUM_JOINTS; ++i)
  {
    const auto &c = JOINT_CONFIGS[i];
    std::ostringstream j;
    j << "# " << c.name << "  " << (int)c.dxl_id << "  " << c.active << "  " << c.has_gravity << "  "
      << c.g_dob << "  " << DYN_D[i] << "  " << c.current_clip_raw * CURRENT_UNIT_MA;
    tel.note(j.str());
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

  int ret = 0;
  robot_system robot;
  dynamixel_io io(&robot);
  telemetry tel; // always on: telemetry/<date>_<time>/
  if (tel.start(std::string(MC_PROJECT_DIR) + "/telemetry"))
    write_settings(tel);

  try
  {
    io.open(); // current-control mode, torque on, zero goal current
    system_controller motion_control_system(&robot, &io);
    motion_control_system.set_telemetry(&tel);
    gui mc_gui("main window");

    std::cout << "\nI/O thread " << crane::IO_HZ << "Hz, control loop " << crane::CONTROL_HZ << "Hz.";
    std::cout << "\nTorque on, idle (zero current). Click position_control to hold the current posture.";
    print_mode_keys();

    io.start();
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
    io.close();
    motion_control_system.save_log("crane_motion_log.csv");
  }
  catch (const std::exception &e)
  {
    std::cerr << "Error: " << e.what() << "\n";
    tel.event(0.0, std::string("start-up error: ") + e.what());
    g_stop_requested.store(true);
    io.close();
    ret = 1;
  }

  tel.stop();
  platform::timer_end();
  return ret;
}
