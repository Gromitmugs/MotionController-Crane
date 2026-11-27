// Opens the GUI without the robot (no serial port), like the reference
// gui_test. Joint values stay at zero; buttons only change robot_system state.
#include <iostream>
#include "gui.h"
#include "robot_system.h"

int main()
{
  robot_system robot;
  gui mc_gui("main window");
  mc_gui.bind_robot_system_ptr(&robot);
  mc_gui.register_widget("button", mc::widget::buttons, true);
  mc_gui.register_widget("display_robot", mc::widget::display_robot, true);
  mc_gui.register_widget("control_mode_selection", mc::widget::control_mode_selection, true);
  mc_gui.register_widget("record_mode_selection", mc::widget::record_mode_selection, true);
  mc_gui.register_widget("plot_state", mc::widget::plot_state, true);

  if (mc_gui.draw(nullptr) == gui::SUCCEESS)
    std::cout << "gui is successfully finished" << std::endl;
  else
    std::cerr << "gui process is failed" << std::endl;
  return 0;
}
