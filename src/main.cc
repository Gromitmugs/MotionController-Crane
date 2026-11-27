#include <atomic>
#include <chrono>
#include <csignal>
#include <iostream>
#include <thread>

#include "dynamixel_io.h"
#include "platform.h"
#include "robot_system.h"
#include "system_controller.h"

// Mode at start-up. position_control holds the posture measured at start-up,
// like dob_test_unified.cpp. (idle = zero current: the arm goes limp.)
constexpr mc::control_mode INITIAL_CONTROL_MODE = mc::position_control;

static std::atomic<bool> g_stop_requested{false};
static void signal_handler(int) { g_stop_requested.store(true); }

static void print_mode_keys()
{
  std::cout << "\nKeys:";
  for (int m = 0; m < mc::control_mode_size; ++m)
    std::cout << "  [" << m << "] " << mc::control_mode_name(m);
  std::cout << "  [q] quit\n\n";
}

// Replaces the reference GUI buttons: number keys select the control mode.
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

int main()
{
  std::signal(SIGINT, signal_handler);
  std::signal(SIGTERM, signal_handler);
  platform::timer_begin();
  platform::set_current_thread_priority(platform::thread_role::control);

  int ret = 0;
  robot_system robot;
  robot.control_mode_request.store(INITIAL_CONTROL_MODE);
  dynamixel_io io(&robot);

  try
  {
    io.open();
    system_controller motion_control_system(&robot, &io);

    std::cout << "\nI/O thread " << crane::IO_HZ << "Hz, control loop " << crane::CONTROL_HZ << "Hz.";
    print_mode_keys();

    io.start();
    std::thread keyboard_thread(keyboard_thread_func, &robot);

    motion_control_system.run(g_stop_requested);

    g_stop_requested.store(true);
    if (keyboard_thread.joinable())
      keyboard_thread.join();

    std::cout << "\nStopping...\n";
    io.close();
    motion_control_system.save_log("crane_motion_log.csv");
  }
  catch (const std::exception &e)
  {
    std::cerr << "Error: " << e.what() << "\n";
    g_stop_requested.store(true);
    io.close();
    ret = 1;
  }

  platform::timer_end();
  return ret;
}
