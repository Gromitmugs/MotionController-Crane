#ifndef MOTIONCONTROL_MODE_DEFINITION_H
#define MOTIONCONTROL_MODE_DEFINITION_H
namespace mc
{
  // Add a new entry here and a matching lambda in src/controller.cc
  // register_controller(). It becomes selectable with its number key.
  enum control_mode
  {
    idle,
    position_control,
    control_mode_size,
  };

  inline const char *control_mode_name(int mode)
  {
    switch (mode)
    {
    case idle:
      return "idle";
    case position_control:
      return "position_control";
    default:
      return "unknown";
    }
  }
} // namespace mc
#endif // MOTIONCONTROL_MODE_DEFINITION_H
