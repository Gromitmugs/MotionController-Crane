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
#include <climits>
#include <cstdlib>
#include <cstring>
#include <fstream>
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

  int serial_latency_timer_ms(const std::string &port)
  {
    // HKLM\SYSTEM\CurrentControlSet\Enum\FTDIBUS\<device>\<instance>\Device Parameters
    //   PortName = "COM3", LatencyTimer = 16
    HKEY bus;
    if (RegOpenKeyExA(HKEY_LOCAL_MACHINE, "SYSTEM\\CurrentControlSet\\Enum\\FTDIBUS", 0, KEY_READ, &bus) != ERROR_SUCCESS)
      return -1;
    int result = -1;
    char dev[256];
    for (DWORD i = 0; result < 0; ++i)
    {
      DWORD dev_len = sizeof(dev);
      if (RegEnumKeyExA(bus, i, dev, &dev_len, nullptr, nullptr, nullptr, nullptr) != ERROR_SUCCESS)
        break;
      HKEY dev_key;
      if (RegOpenKeyExA(bus, dev, 0, KEY_READ, &dev_key) != ERROR_SUCCESS)
        continue;
      char inst[256];
      for (DWORD k = 0; result < 0; ++k)
      {
        DWORD inst_len = sizeof(inst);
        if (RegEnumKeyExA(dev_key, k, inst, &inst_len, nullptr, nullptr, nullptr, nullptr) != ERROR_SUCCESS)
          break;
        const std::string params = std::string(inst) + "\\Device Parameters";
        char name[64] = {};
        DWORD name_len = sizeof(name);
        DWORD latency = 0, lat_len = sizeof(latency);
        if (RegGetValueA(dev_key, params.c_str(), "PortName", RRF_RT_REG_SZ, nullptr, name, &name_len) == ERROR_SUCCESS &&
            port == name &&
            RegGetValueA(dev_key, params.c_str(), "LatencyTimer", RRF_RT_REG_DWORD, nullptr, &latency, &lat_len) == ERROR_SUCCESS)
          result = static_cast<int>(latency);
      }
      RegCloseKey(dev_key);
    }
    RegCloseKey(bus);
    return result;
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

  int serial_latency_timer_ms(const std::string &port)
  {
    // Resolve symlinks such as /dev/serial/by-id/... to /dev/ttyUSBn
    char resolved[PATH_MAX];
    const std::string real = realpath(port.c_str(), resolved) ? std::string(resolved) : port;
    const auto slash = real.find_last_of('/');
    const std::string dev = slash == std::string::npos ? real : real.substr(slash + 1);
    std::ifstream f("/sys/bus/usb-serial/devices/" + dev + "/latency_timer");
    int ms = -1;
    if (f >> ms)
      return ms;
    return -1;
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
