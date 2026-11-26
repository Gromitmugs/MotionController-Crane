#include "platform.h"
#include <iostream>

#ifdef _WIN32
#include <windows.h> // NOMINMAX is set in CMakeLists.txt
#include <conio.h>
#else
#include <pthread.h>
#include <sched.h>
#include <termios.h>
#include <unistd.h>
#include <poll.h>
#include <cstring>
#endif

namespace platform
{
#ifdef _WIN32
  // ------------------------------------------------------------------ Windows
  void timer_begin() { timeBeginPeriod(1); }
  void timer_end() { timeEndPeriod(1); }

  bool set_current_thread_priority(thread_role role)
  {
    const int prio = (role == thread_role::io) ? THREAD_PRIORITY_TIME_CRITICAL
                                               : THREAD_PRIORITY_ABOVE_NORMAL;
    return SetThreadPriority(GetCurrentThread(), prio) != 0;
  }

  keyboard::keyboard() {}
  keyboard::~keyboard() {}

  int keyboard::poll()
  {
    if (!_kbhit())
      return -1;
    return _getch();
  }

#else
  // ------------------------------------------------------------------ Linux
  void timer_begin() {}
  void timer_end() {}

  bool set_current_thread_priority(thread_role role)
  {
    // I/O above control, both below kernel threads (99).
    sched_param sp{};
    sp.sched_priority = (role == thread_role::io) ? 80 : 70;
    int err = pthread_setschedparam(pthread_self(), SCHED_FIFO, &sp);
    if (err != 0)
    {
      std::cerr << "[warning] SCHED_FIFO for " << (role == thread_role::io ? "I/O" : "control")
                << " thread not permitted (" << std::strerror(err)
                << "). Running at normal priority -- run with sudo or set an rtprio limit.\n";
      return false;
    }
    return true;
  }

  static termios g_saved_termios;

  keyboard::keyboard()
  {
    if (!isatty(STDIN_FILENO) || tcgetattr(STDIN_FILENO, &g_saved_termios) != 0)
      return;
    termios raw = g_saved_termios;
    raw.c_lflag &= ~(ICANON | ECHO); // single keys, no echo; ISIG kept so Ctrl+C still works
    raw.c_cc[VMIN] = 0;
    raw.c_cc[VTIME] = 0;
    if (tcsetattr(STDIN_FILENO, TCSANOW, &raw) == 0)
      restore_needed_ = true;
  }

  keyboard::~keyboard()
  {
    if (restore_needed_)
      tcsetattr(STDIN_FILENO, TCSANOW, &g_saved_termios);
  }

  int keyboard::poll()
  {
    pollfd pfd{STDIN_FILENO, POLLIN, 0};
    if (::poll(&pfd, 1, 0) <= 0 || !(pfd.revents & POLLIN))
      return -1;
    unsigned char c = 0;
    if (read(STDIN_FILENO, &c, 1) != 1)
      return -1;
    return c;
  }
#endif
} // namespace platform
