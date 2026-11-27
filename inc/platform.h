#ifndef MOTIONCONTROL_PLATFORM_H
#define MOTIONCONTROL_PLATFORM_H
// OS-specific helpers (Windows / Linux) kept in one place.

#include <string>

namespace platform
{
  // 1 ms scheduler resolution on Windows; no-op on Linux.
  void timer_begin();
  void timer_end();

  enum class thread_role
  {
    control, // control loop
    io       // Dynamixel I/O thread, highest priority
  };
  // Raise the calling thread's priority. Linux uses SCHED_FIFO, which needs
  // root or an rtprio limit; returns false (and the program keeps running at
  // normal priority) if that is not allowed.
  bool set_current_thread_priority(thread_role role);

  // USB-serial latency timer of a port in ms (FTDI driver setting; the
  // Dynamixel needs 1 ms). -1 if unknown. Windows: from the registry.
  // Linux: from /sys (port like /dev/ttyUSB0).
  int serial_latency_timer_ms(const std::string &port);

  // Non-blocking single-key console input.
  class keyboard
  {
  public:
    keyboard();  // Linux: switches the terminal to raw, no-echo mode
    ~keyboard(); // restores the terminal
    keyboard(const keyboard &) = delete;
    keyboard &operator=(const keyboard &) = delete;
    // Returns the pressed key, or -1 if none is waiting.
    int poll();

  private:
    bool restore_needed_ = false; // Linux: terminal settings were changed
  };
} // namespace platform
#endif // MOTIONCONTROL_PLATFORM_H
