#ifndef MOTIONCONTROL_GUI_H
#define MOTIONCONTROL_GUI_H
// Main window (GLFW + OpenGL3 + Dear ImGui + ImPlot), ported from the
// reference MotionController. Widgets are registered by name and placed with
// config/layout.json.
#include <atomic>
#include <iostream>
#include <string>
#include <unordered_map>
#include <utility>
#include "gui_widget.h"
#include "layout.h"
#include "robot_system.h"

struct GLFWwindow;

class gui
{
  using gui_widget_method = void (*)(robot_system *robot_system_ptr);

public:
  static const int SUCCEESS = 0;
  static const int FAIL = -1;

  explicit gui(const char *window_name)
      : window_name_(window_name),
        layout_(MC_CONFIG_DIR "/layout.json")
  {
    std::cout << "constructor gui" << std::endl;
  }

  // Blocks until the window is closed ('q', window close button, "close"
  // button) or stop_requested becomes true.
  int draw(const std::atomic<bool> *stop_requested);

  int register_widget(const char *name, gui_widget_method method, bool initial_state)
  {
    if (name_to_show_flag_and_widget.count(name) == 0)
    {
      name_to_show_flag_and_widget[name] = std::make_pair(initial_state, method);
      std::cout << "widget: " << name << " is registered" << std::endl;
      return SUCCEESS;
    }
    std::cerr << "You can not register widget on this name!!" << std::endl;
    return FAIL;
  }

  void bind_robot_system_ptr(robot_system *robot_system_ptr) { robot_system_ptr_ = robot_system_ptr; }

private:
  static const int SLEEP_MILLI_TIME = 20;
  std::string window_name_;
  GLFWwindow *window_ptr_ = nullptr;
  std::unordered_map<std::string, std::pair<bool, gui_widget_method>> name_to_show_flag_and_widget;
  robot_system *robot_system_ptr_ = nullptr;
  mc::layout layout_;

  void show_widgets(const std::string &widget_name);
  void draw_windows();
};
#endif // MOTIONCONTROL_GUI_H
