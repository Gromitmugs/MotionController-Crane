#ifndef MOTIONCONTROL_MODE_DEFINITION_H
#define MOTIONCONTROL_MODE_DEFINITION_H
namespace mc
{
  // Add a new entry here and a matching lambda in src/controller.cc
  // register_controller(). It gets a GUI button and a number key.
  enum control_mode
  {
    idle,                  // every arm: zero current (torque on, limp)
    arm1_position_control, // arm1 holds its posture; other arms stay at zero current
    control_mode_size,
  };

  inline const char *control_mode_name(int mode)
  {
    switch (mode)
    {
    case idle:
      return "idle";
    case arm1_position_control:
      return "arm1_position_control";
    default:
      return "unknown";
    }
  }

  // Same states as the reference. The GUI sets the *_requesting states,
  // the control loop moves them on.
  enum record_mode
  {
    not_record,
    record_requesting,
    record_stop_requesting,
    record_pose_requesting,
    record_pose,
    recording,
    record_mode_size
  };

  // Threads/tasks whose timing is shown in the GUI "display_robot" panel.
  // (The reference's 4th slot, adread_sensor, is the Dynamixel I/O thread here.)
  namespace thread
  {
    enum thread_list
    {
      compute_engine,
      read_sensor,
      write_output,
      io_thread, // arm1's Dynamixel I/O thread
      thread_list_size
    };
  } // namespace thread
} // namespace mc
#endif // MOTIONCONTROL_MODE_DEFINITION_H
