#include "dynamixel_io.h"
#include <chrono>
#include <iostream>
#include <stdexcept>
#include <string>

#ifdef _WIN32
#include <windows.h> // NOMINMAX is set in CMakeLists.txt
#endif

using namespace crane;

static int32_t to_signed32(uint32_t v) { return static_cast<int32_t>(v); }

void dynamixel_io::open()
{
  port_ = dynamixel::PortHandler::getPortHandler(DEVICENAME);
  packet_ = dynamixel::PacketHandler::getPacketHandler(PROTOCOL_VERSION);

  if (!port_->openPort())
    throw std::runtime_error(std::string("Failed to open port ") + DEVICENAME);
  opened_ = true;
  if (!port_->setBaudRate(BAUDRATE))
    throw std::runtime_error("Failed to set baudrate " + std::to_string(BAUDRATE));

  for (const auto &j : robot_->joints)
  {
    if (!j.active)
    {
      std::cout << j.name << " (ID " << (int)j.dxl_id << ") inactive -- skipping setup\n";
      continue;
    }
    uint8_t dxl_error = 0;
    packet_->write1ByteTxRx(port_, j.dxl_id, ADDR_TORQUE_ENABLE, 0, &dxl_error);
    packet_->write1ByteTxRx(port_, j.dxl_id, ADDR_OPERATING_MODE, CURRENT_CONTROL_MODE, &dxl_error);

    uint8_t actual_mode = 0;
    packet_->read1ByteTxRx(port_, j.dxl_id, ADDR_OPERATING_MODE, &actual_mode, &dxl_error);
    std::cout << j.name << " (ID " << (int)j.dxl_id << ") operating mode -> "
              << (int)actual_mode << " (expect 0 = current control)\n";
    if (actual_mode != CURRENT_CONTROL_MODE)
      throw std::runtime_error("Failed to set current control mode for " + j.name);

    packet_->write2ByteTxRx(port_, j.dxl_id, ADDR_GOAL_CURRENT, 0, &dxl_error);
    packet_->write1ByteTxRx(port_, j.dxl_id, ADDR_TORQUE_ENABLE, 1, &dxl_error);
  }

  sync_read_ = std::make_unique<dynamixel::GroupSyncRead>(port_, packet_, ADDR_PRESENT_VELOCITY, 8);
  for (const auto &j : robot_->joints)
    if (!sync_read_->addParam(j.dxl_id))
      throw std::runtime_error("Failed to add " + j.name + " to GroupSyncRead");

  sync_write_ = std::make_unique<dynamixel::GroupSyncWrite>(port_, packet_, ADDR_GOAL_CURRENT, 2);

  int init_result = sync_read_->txRxPacket();
  if (init_result != COMM_SUCCESS)
    throw std::runtime_error("Initial GroupSyncRead failed (comm_result=" + std::to_string(init_result) +
                             "). Check all 8 motors are powered and wired.");

  for (int i = 0; i < NUM_JOINTS; ++i)
  {
    const auto &j = robot_->joints[i];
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
#ifdef _WIN32
  SetThreadPriority(GetCurrentThread(), THREAD_PRIORITY_TIME_CRITICAL);
#endif
  auto next_time = std::chrono::steady_clock::now();
  const auto period = std::chrono::duration_cast<std::chrono::steady_clock::duration>(
      std::chrono::duration<double>(IO_DT));

  while (running_.load())
  {
    next_time += period;
    total_cycles_++;

    sync_write_->clearParam();
    {
      std::lock_guard<std::mutex> lock(mutex_);
      for (int i = 0; i < NUM_JOINTS; ++i)
      {
        if (!robot_->joints[i].active)
          continue;
        uint8_t data_byte[2];
        uint16_t raw_u16 = static_cast<uint16_t>(shared_[i].goal_current_raw & 0xFFFF);
        data_byte[0] = DXL_LOBYTE(raw_u16);
        data_byte[1] = DXL_HIBYTE(raw_u16);
        sync_write_->addParam(robot_->joints[i].dxl_id, data_byte);
      }
    }
    sync_write_->txPacket();

    if (sync_read_->txRxPacket() == COMM_SUCCESS)
    {
      std::lock_guard<std::mutex> lock(mutex_);
      for (int i = 0; i < NUM_JOINTS; ++i)
      {
        uint8_t id = robot_->joints[i].dxl_id;
        uint32_t vel_u = sync_read_->getData(id, ADDR_PRESENT_VELOCITY, 4);
        uint32_t pos_u = sync_read_->getData(id, ADDR_PRESENT_POSITION, 4);
        shared_[i].theta_dot = to_signed32(vel_u) * VELOCITY_UNIT_RAD_S;
        shared_[i].theta = to_signed32(pos_u) * POSITION_UNIT_RAD;
      }
    }
    else
    {
      skipped_cycles_++;
    }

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
    robot_->joints[i].data[mc::response][mc::x] = shared_[i].theta;
    robot_->joints[i].data[mc::response][mc::dx] = shared_[i].theta_dot;
  }
}

void dynamixel_io::write()
{
  std::lock_guard<std::mutex> lock(mutex_);
  for (int i = 0; i < NUM_JOINTS; ++i)
  {
    if (!robot_->joints[i].active)
      continue;
    shared_[i].goal_current_raw = static_cast<int>(robot_->joints[i].data[mc::output][mc::current_raw]);
  }
}

void dynamixel_io::disable_all()
{
  for (const auto &j : robot_->joints)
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
  }
}
