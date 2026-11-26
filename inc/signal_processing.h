#ifndef MOTIONCONTROL_SIGNAL_PROCESSING_H
#define MOTIONCONTROL_SIGNAL_PROCESSING_H
#include <cmath>

namespace mc
{
  template <typename T>
  class signal
  {
  public:
    // Exact (ZOH) discretisation of the DOB used in dob_test_unified.cpp.
    //   integral <- e^{-g dt} integral + (1 - e^{-g dt}) / g * f_out
    //   f_dis     = g (J dx - integral)
    static void disturbance_observer_zoh(T dt, T dob_gain, T J, T dx, T f_out, T &integral, T &f_dis)
    {
      const T pole = std::exp(-dob_gain * dt);
      integral = pole * integral + (1.0 - pole) / dob_gain * f_out;
      f_dis = dob_gain * (J * dx - integral);
    }
  };
} // namespace mc
#endif // MOTIONCONTROL_SIGNAL_PROCESSING_H
