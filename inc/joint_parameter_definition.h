#ifndef MOTIONCONTROL_JOINT_PARAMETER_DEFINITION_H
#define MOTIONCONTROL_JOINT_PARAMETER_DEFINITION_H
// Rotary joints: "x" is an angle [rad], "f" is a torque [Nm].
namespace mc
{
  enum type
  {
    command,   // trajectory command (x_cmd, dx_cmd)
    response,  // measured / estimated values
    reference, // controller reference torque (f_ref)
    output,    // torque sent to the motor (f_out) and its current
    type_size
  };

  enum state
  {
    x,            // angle [rad]
    dx,           // angular velocity [rad/s]
    f,            // torque [Nm]
    f_dis,        // DOB disturbance estimate tau_dis_hat [Nm]
    f_res,        // reaction torque estimate tau_res [Nm]
    inertia,      // effective (posture-dependent) inertia J_eff [kg m^2]
    gravity,      // model gravity torque [Nm]
    dob_integral, // ZOH DOB internal state
    current_raw,       // goal current sent to the motor (after the clip) [Dynamixel raw units]
    current_unclipped, // goal current before the clip [raw units]
    current_present,   // current measured by the motor [raw units]
    state_size
  };

  enum parameter
  {
    damper,        // viscous friction D [Nm s/rad]
    g_dis,         // DOB cutoff [rad/s]
    current_limit, // goal-current clip [raw units]
    parameter_size
  };
} // namespace mc
#endif // MOTIONCONTROL_JOINT_PARAMETER_DEFINITION_H
