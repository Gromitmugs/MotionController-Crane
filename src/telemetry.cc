#include "telemetry.h"
#include <chrono>
#include <cstdio>
#include <ctime>
#include <filesystem>
#include <iostream>

using namespace crane;

static constexpr size_t MAX_PENDING = 25000; // ~50 s at 500 Hz (~40 MB); drop beyond (writer stuck)

bool telemetry::start(const std::string &base_dir, const std::vector<std::string> &arm_names)
{
  arm_names_ = arm_names;
  arm_names_.resize(MAX_ARMS);
  std::time_t now = std::time(nullptr);
  char stamp[64];
  std::strftime(stamp, sizeof(stamp), "%Y-%m-%d_%H-%M-%S", std::localtime(&now));
  const std::filesystem::path dir = std::filesystem::path(base_dir) / stamp;
  std::error_code ec;
  std::filesystem::create_directories(dir, ec);
  dir_ = dir.string();

  csv_.open(dir / "telemetry.csv");
  events_.open(dir / "events.log");
  if (!csv_ || !events_)
  {
    std::cerr << "Telemetry: cannot write to " << dir_ << " -- telemetry disabled\n";
    csv_.close();
    events_.close();
    return false;
  }
  write_header();
  pending_.reserve(1024);
  running_.store(true);
  thread_ = std::thread(&telemetry::writer_loop, this);
  std::cout << "Telemetry: " << dir_ << "\n";
  return true;
}

void telemetry::stop()
{
  if (!running_.exchange(false))
    return;
  if (thread_.joinable())
    thread_.join();
  csv_.close();
  events_.close();
  std::cout << "Telemetry saved: " << dir_ << "\n";
}

void telemetry::push(const telemetry_sample &s)
{
  if (!running_.load())
    return;
  std::lock_guard<std::mutex> lock(mutex_);
  if (pending_.size() >= MAX_PENDING)
  {
    dropped_++;
    return;
  }
  pending_.push_back(s);
}

void telemetry::event(double t, const std::string &msg)
{
  char prefix[48];
  std::snprintf(prefix, sizeof(prefix), "t=%.3f  ", t);
  if (!running_.load())
  {
    std::cout << "[event] " << prefix << msg << "\n"; // only outside the control loop
    return;
  }
  std::lock_guard<std::mutex> lock(mutex_);
  pending_events_.push_back(prefix + msg);
}

void telemetry::note(const std::string &msg)
{
  std::lock_guard<std::mutex> lock(mutex_);
  pending_events_.push_back(msg);
}

void telemetry::writer_loop()
{
  std::vector<telemetry_sample> samples;
  std::vector<std::string> events;
  samples.reserve(1024);
  long reported_dropped = 0;
  bool last_round = false;
  while (true)
  {
    if (!running_.load())
      last_round = true; // write whatever is left, then exit
    else
      std::this_thread::sleep_for(std::chrono::milliseconds(100));

    long dropped;
    {
      std::lock_guard<std::mutex> lock(mutex_);
      samples.swap(pending_);
      events.swap(pending_events_);
      dropped = dropped_;
    }
    for (const auto &s : samples)
      write_sample(s);
    for (const auto &e : events)
    {
      events_ << e << "\n";
      if (e.rfind("t=", 0) == 0) // timed events also go to the console (settings lines don't)
        std::cout << "[event] " << e << "\n";
    }
    if (dropped != reported_dropped)
    {
      events_ << "telemetry: " << (dropped - reported_dropped) << " samples dropped (disk too slow)\n";
      reported_dropped = dropped;
    }
    samples.clear();
    events.clear();
    csv_.flush();
    events_.flush();
    if (last_round)
      break;
  }
}

void telemetry::write_header()
{
  // Per arm: <arm>_io_*, then <arm>_<joint>_<field>
  csv_ << "t,dt_ms,mode,step,exec_us";
  static const char *io_fields[] = {"io_age_us", "io_reads", "io_skipped", "io_comm", "io_watchdog"};
  static const char *fields[] = {"x", "dx", "x_cmd", "f_ref", "f_out", "f_dis", "f_res",
                                 "J", "g", "i_unclipped_mA", "i_cmd_mA", "i_present_mA"};
  for (const auto &arm : arm_names_)
  {
    if (arm.empty())
      continue;
    for (const char *f : io_fields)
      csv_ << "," << arm << "_" << f;
    for (const char *joint : JOINT_NAMES)
      for (const char *f : fields)
        csv_ << "," << arm << "_" << joint << "_" << f;
  }
  csv_ << "\n";
}

void telemetry::write_sample(const telemetry_sample &s)
{
  char buf[256];
  std::snprintf(buf, sizeof(buf), "%.4f,%.3f,%d,%lld,%lld", s.t, s.dt * 1e3, s.mode, s.step, s.exec_us);
  csv_ << buf;
  for (size_t a = 0; a < arm_names_.size(); ++a)
  {
    if (arm_names_[a].empty())
      continue;
    const auto &ta = s.arm[a];
    std::snprintf(buf, sizeof(buf), ",%lld,%ld,%ld,%d,%ld", ta.io_age_us, ta.io_reads, ta.io_skipped, ta.io_comm,
                  ta.io_watchdog);
    csv_ << buf;
    for (const auto &j : ta.joint)
    {
      std::snprintf(buf, sizeof(buf), ",%.5f,%.4f,%.5f,%.5f,%.5f,%.5f,%.5f,%.6g,%.5f,%.1f,%.1f,%.1f",
                    j.x, j.dx, j.x_cmd, j.f_ref, j.f_out, j.f_dis, j.f_res, j.inertia, j.gravity,
                    j.i_unclipped_mA, j.i_cmd_mA, j.i_present_mA);
      csv_ << buf;
    }
  }
  csv_ << "\n";
}
