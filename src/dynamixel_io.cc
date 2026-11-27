#include "dynamixel_io.h"
#include <chrono>
#include <iostream>
#include <stdexcept>
#include <string>
#include <thread>
#include "platform.h"

using namespace crane;

static int32_t to_signed32(uint32_t v) { return static_cast<int32_t>(v); }

static long long now_us()
{
  return std::chrono::duration_cast<std::chrono::microseconds>(
             std::chrono::steady_clock::now().time_since_epoch())
      .count();
}

void dynamixel_io::open()
{
  // Safe to call again after close().
  const std::string &port_name = arm().cfg.port;
  const int baudrate = arm().cfg.baudrate;
  std::cout << "--- " << arm().name() << " (" << arm().cfg.bilateral_role << ") on " << port_name << " @ " << baudrate << "\n";
  if (!port_)
    port_ = dynamixel::PortHandler::getPortHandler(port_name.c_str());
  packet_ = dynamixel::PacketHandler::getPacketHandler(PROTOCOL_VERSION);
  for (auto &s : shared_)
    s = shared_joint_io{}; // never resend a goal current from a previous session
  last_write_time_us_.store(0);

  if (!port_->openPort())
    throw std::runtime_error(arm().name() + ": failed to open port " + port_name);
  opened_ = true;
  if (!port_->setBaudRate(baudrate))
    throw std::runtime_error(arm().name() + ": failed to set baudrate " + std::to_string(baudrate));

  for (const auto &j : joints())
  {
    if (!j.active)
    {
      std::cout << j.name << " (ID " << (int)j.dxl_id << ") inactive -- skipping setup\n";
      continue;
    }
    uint8_t dxl_error = 0;
    uint8_t actual_mode = 0xFF;
    bool ok = false;
    for (int attempt = 1; attempt <= 5 && !ok; ++attempt)
    {
      port_->clearPort();
      int rc = packet_->write1ByteTxRx(port_, j.dxl_id, ADDR_TORQUE_ENABLE, 0, &dxl_error);
      if (rc != COMM_SUCCESS || dxl_error)
        std::cout << "  [" << j.name << " try " << attempt << "] torque off: "
                  << packet_->getTxRxResult(rc) << " " << packet_->getRxPacketError(dxl_error) << "\n";

      rc = packet_->write1ByteTxRx(port_, j.dxl_id, ADDR_OPERATING_MODE, CURRENT_CONTROL_MODE, &dxl_error);
      if (rc != COMM_SUCCESS || dxl_error)
        std::cout << "  [" << j.name << " try " << attempt << "] set mode: "
                  << packet_->getTxRxResult(rc) << " " << packet_->getRxPacketError(dxl_error) << "\n";

      actual_mode = 0xFF;
      rc = packet_->read1ByteTxRx(port_, j.dxl_id, ADDR_OPERATING_MODE, &actual_mode, &dxl_error);
      if (rc != COMM_SUCCESS || dxl_error)
        std::cout << "  [" << j.name << " try " << attempt << "] read mode: "
                  << packet_->getTxRxResult(rc) << " " << packet_->getRxPacketError(dxl_error) << "\n";

      ok = (rc == COMM_SUCCESS && actual_mode == CURRENT_CONTROL_MODE);
      if (!ok)
        std::this_thread::sleep_for(std::chrono::milliseconds(20));
    }
    std::cout << j.name << " (ID " << (int)j.dxl_id << ") operating mode -> "
              << (int)actual_mode << " (expect 0 = current control)\n";
    if (!ok)
      throw std::runtime_error(arm().name() + ": failed to set current control mode for " + j.name +
                               " (ID " + std::to_string(j.dxl_id) + ") -- check the ID in " + arm().cfg.file);

    packet_->write2ByteTxRx(port_, j.dxl_id, ADDR_GOAL_CURRENT, 0, &dxl_error);
    packet_->write1ByteTxRx(port_, j.dxl_id, ADDR_TORQUE_ENABLE, 1, &dxl_error);
  }

  sync_read_ = std::make_unique<dynamixel::GroupSyncRead>(port_, packet_, ADDR_PRESENT_CURRENT, 10);
  for (const auto &j : joints())
    if (!sync_read_->addParam(j.dxl_id))
      throw std::runtime_error(arm().name() + ": failed to add " + j.name + " to GroupSyncRead");

  sync_write_ = std::make_unique<dynamixel::GroupSyncWrite>(port_, packet_, ADDR_GOAL_CURRENT, 2);

  int init_result = sync_read_->txRxPacket();
  if (init_result != COMM_SUCCESS)
    throw std::runtime_error(arm().name() + ": initial GroupSyncRead failed (comm_result=" + std::to_string(init_result) +
                             "). Check all 8 motors are powered and wired.");

  for (int i = 0; i < NUM_JOINTS; ++i)
  {
    const auto &j = joints()[i];
    uint32_t vel_u = sync_read_->getData(j.dxl_id, ADDR_PRESENT_VELOCITY, 4);
    uint32_t pos_u = sync_read_->getData(j.dxl_id, ADDR_PRESENT_POSITION, 4);
    shared_[i].theta = to_signed32(pos_u) * POSITION_UNIT_RAD;
    shared_[i].theta_dot = to_signed32(vel_u) * VELOCITY_UNIT_RAD_S;
    std::cout << j.name << " (ID " << (int)j.dxl_id << ") starting at "
              << (shared_[i].theta * 180.0 / M_PI) << " deg"
              << (j.active ? "" : " (inactive, read-only)") << "\n";
  }
}

void dynamixel_io::start()
{
  running_.store(true);
  thread_ = std::thread(&dynamixel_io::io_thread_func, this);
}

void dynamixel_io::io_thread_func()
{
  platform::set_current_thread_priority(platform::thread_role::io);
  auto next_time = std::chrono::steady_clock::now();
  const auto period = std::chrono::duration_cast<std::chrono::steady_clock::duration>(
      std::chrono::duration<double>(IO_DT));

  auto prev_start = std::chrono::steady_clock::now();
  while (running_.load())
  {
    const auto cycle_start = std::chrono::steady_clock::now();
    robot_->io_period_us[arm_index_].store(
        std::chrono::duration_cast<std::chrono::microseconds>(cycle_start - prev_start).count());
    prev_start = cycle_start;
    next_time += period;
    total_cycles_++;

    // Watchdog: a stalled control loop must not leave the last current applied.
    const long long last_write = last_write_time_us_.load();
    const bool command_stale = last_write == 0 ||
                               (now_us() - last_write) > static_cast<long long>(IO_WATCHDOG_S * 1e6);
    if (command_stale && last_write != 0)
      watchdog_cycles_++;

    sync_write_->clearParam();
    {
      std::lock_guard<std::mutex> lock(mutex_);
      for (int i = 0; i < NUM_JOINTS; ++i)
      {
        if (!joints()[i].active)
          continue;
        uint8_t data_byte[2];
        const int goal = command_stale ? 0 : shared_[i].goal_current_raw;
        uint16_t raw_u16 = static_cast<uint16_t>(goal & 0xFFFF);
        data_byte[0] = DXL_LOBYTE(raw_u16);
        data_byte[1] = DXL_HIBYTE(raw_u16);
        sync_write_->addParam(joints()[i].dxl_id, data_byte);
      }
    }
    sync_write_->txPacket();

    const int comm = sync_read_->txRxPacket();
    last_comm_result_.store(comm);
    if (comm == COMM_SUCCESS)
    {
      std::lock_guard<std::mutex> lock(mutex_);
      for (int i = 0; i < NUM_JOINTS; ++i)
      {
        uint8_t id = joints()[i].dxl_id;
        uint32_t cur_u = sync_read_->getData(id, ADDR_PRESENT_CURRENT, 2);
        uint32_t vel_u = sync_read_->getData(id, ADDR_PRESENT_VELOCITY, 4);
        uint32_t pos_u = sync_read_->getData(id, ADDR_PRESENT_POSITION, 4);
        shared_[i].present_current_raw = static_cast<int16_t>(cur_u & 0xFFFF);
        shared_[i].theta_dot = to_signed32(vel_u) * VELOCITY_UNIT_RAD_S;
        shared_[i].theta = to_signed32(pos_u) * POSITION_UNIT_RAD;
      }
      read_count_++;
      last_read_time_us_.store(std::chrono::duration_cast<std::chrono::microseconds>(
                                   std::chrono::steady_clock::now().time_since_epoch())
                                   .count());
    }
    else
    {
      skipped_cycles_++;
    }
    robot_->io_takt_us[arm_index_].store(
        std::chrono::duration_cast<std::chrono::microseconds>(std::chrono::steady_clock::now() - cycle_start).count());

    if (std::chrono::steady_clock::now() < next_time)
      std::this_thread::sleep_until(next_time);
    else
      next_time = std::chrono::steady_clock::now();
  }
}

void dynamixel_io::read()
{
  std::lock_guard<std::mutex> lock(mutex_);
  for (int i = 0; i < NUM_JOINTS; ++i)
  {
    joints()[i].data[mc::response][mc::x] = shared_[i].theta;
    joints()[i].data[mc::response][mc::dx] = shared_[i].theta_dot;
    joints()[i].data[mc::response][mc::current_present] = shared_[i].present_current_raw;
  }
}

long long dynamixel_io::last_read_age_us() const
{
  const long long last = last_read_time_us_.load();
  if (last == 0)
    return -1;
  const long long now = std::chrono::duration_cast<std::chrono::microseconds>(
                            std::chrono::steady_clock::now().time_since_epoch())
                            .count();
  return now - last;
}

void dynamixel_io::write()
{
  std::lock_guard<std::mutex> lock(mutex_);
  for (int i = 0; i < NUM_JOINTS; ++i)
  {
    if (!joints()[i].active)
      continue;
    shared_[i].goal_current_raw = static_cast<int>(joints()[i].data[mc::output][mc::current_raw]);
  }
  last_write_time_us_.store(now_us());
}

void dynamixel_io::disable_all()
{
  for (const auto &j : joints())
  {
    if (!j.active)
      continue;
    uint8_t dxl_error = 0;
    packet_->write2ByteTxRx(port_, j.dxl_id, ADDR_GOAL_CURRENT, 0, &dxl_error);
    packet_->write1ByteTxRx(port_, j.dxl_id, ADDR_TORQUE_ENABLE, 0, &dxl_error);
  }
}

void dynamixel_io::close()
{
  running_.store(false);
  if (thread_.joinable())
    thread_.join();
  if (opened_)
  {
    disable_all();
    port_->closePort();
    opened_ = false;
    std::cout << arm().name() << ": torque disabled, port closed.\n";
  }
}
