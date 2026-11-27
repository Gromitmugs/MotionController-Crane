#ifndef MOTIONCONTROL_GUI_WIDGET_H
#define MOTIONCONTROL_GUI_WIDGET_H
// GUI panels, same set and look as the reference MotionController:
//   button, display_robot, control_mode_selection, record_mode_selection, plot_state
// Positions/sizes come from config/layout.json.
//
// The panels read joint data while the control thread writes it, without a
// lock (as in the reference). That is fine for display; never write joint
// data from here -- only the atomics in robot_system.
#include <iostream>
#include <string>
#include <vector>
#include "imgui.h"
#include "implot.h"
#include "mode_definition.h"
#include "robot_system.h"

namespace mc
{
  void gui_request_close(); // closes the main window (src/gui.cc)

  struct scrolling_buffer
  {
    int max_size;
    int offset;
    ImVector<ImVec2> data;
    scrolling_buffer(int max_size = 2000)
    {
      this->max_size = max_size;
      offset = 0;
      data.reserve(max_size);
    }
    void add_point(float x, float y)
    {
      if (data.size() < max_size)
        data.push_back(ImVec2(x, y));
      else
      {
        data[offset] = ImVec2(x, y);
        offset = (offset + 1) % max_size;
      }
    }
    void erase()
    {
      if (data.size() > 0)
      {
        data.shrink(0);
        offset = 0;
      }
    }
  };

  class widget
  {
// The macros act on `jts`, the joints of one arm (auto &jts = robot_system_ptr->arms[a].joints;)
#define x_res(n) jts[(n)].data[mc::response][mc::x]
#define dx_res(n) jts[(n)].data[mc::response][mc::dx]
#define x_cmd(n) jts[(n)].data[mc::command][mc::x]
#define f_dis(n) jts[(n)].data[mc::response][mc::f_dis]
#define i_out(n) jts[(n)].data[mc::output][mc::current_raw]

  public:
    static void buttons(robot_system *robot_system_ptr)
    {
      (void)(robot_system_ptr);
      ImGui::Columns(3, "button");
      if (ImGui::Button("start", ImVec2(-1.0f, 0.0f)))
      {
        std::cout << "start clicked" << std::endl;
      }
      ImGui::NextColumn();
      if (ImGui::Button("stop", ImVec2(-1.0f, 0.0f)))
      {
        std::cout << "stop clicked" << std::endl;
      }
      ImGui::NextColumn();
      if (ImGui::Button("close", ImVec2(-1.0f, 0.0f)))
      {
        std::cout << "close clicked" << std::endl;
        gui_request_close();
      }
    }

    static void display_robot(robot_system *robot_system_ptr)
    {
      // Mode, then [task time, period] for compute_engine, read_sensor,
      // write_output and arm1's Dynamixel I/O thread.
      ImGui::Columns(9, "takt time");
      ImGui::Text("Mode: %d ", static_cast<int>(robot_system_ptr->get_control_mode()));
      for (int k = 0; k < mc::thread::thread_list_size; ++k)
      {
        const bool io = (k == mc::thread::io_thread);
        ImGui::NextColumn();
        ImGui::Text("Time: %lld [us]", io ? robot_system_ptr->io_takt_us[0].load() : robot_system_ptr->task_takt_times[k].load());
        ImGui::NextColumn();
        ImGui::Text("Time: %lld [us]", io ? robot_system_ptr->io_period_us[0].load() : robot_system_ptr->timer_sampling_times[k].load());
      }
      ImGui::Columns(1);
      ImGui::Separator();

      ImGui::Columns(5, "motion_header_column");
      ImGui::Text("joint");
      ImGui::NextColumn();
      ImGui::Text("position");
      ImGui::NextColumn();
      ImGui::Text("velocity");
      ImGui::NextColumn();
      ImGui::Text("current");
      ImGui::NextColumn();
      ImGui::Text("time");
      ImGui::NextColumn();
      ImGui::Columns(1);
      ImGui::Separator();

      for (size_t a = 0; a < robot_system_ptr->arms.size(); ++a)
      {
        const auto &arm = robot_system_ptr->arms[a];
        if (!arm.enabled())
        {
          ImGui::TextDisabled("%s (%s): disabled in %s", arm.name().c_str(), arm.cfg.bilateral_role.c_str(), arm.cfg.file.c_str());
          continue;
        }
        ImGui::Text("%s (%s)  %s  I/O %lld / %lld [us]", arm.name().c_str(), arm.cfg.bilateral_role.c_str(),
                    arm.cfg.port.c_str(), robot_system_ptr->io_takt_us[a].load(), robot_system_ptr->io_period_us[a].load());
        const auto &jts = arm.joints;
        for (size_t i = 0; i < jts.size(); ++i)
        {
          ImGui::Columns(5, "motion_display_column");
          ImGui::Text("joint %d", static_cast<int>(i));
          ImGui::NextColumn();
          ImGui::Text("%+05.5lf", x_res(i)); // position [rad]
          ImGui::NextColumn();
          ImGui::Text("%+05.5lf", dx_res(i)); // velocity [rad/s]
          ImGui::NextColumn();
          ImGui::Text("%+05.5lf", i_out(i) * crane::CURRENT_UNIT_MA); // goal current [mA]
          ImGui::NextColumn();
          ImGui::Text("%+05.5lf", robot_system_ptr->time); // [s]
          ImGui::NextColumn();
          ImGui::Columns(1);
        }
        ImGui::Separator();
      }
    }

    static void control_mode_selection(robot_system *robot_system_ptr)
    {
      ImGui::Columns(mc::control_mode_size, "control mode");
      for (int i = 0; i < mc::control_mode_size; ++i)
      {
        std::string mode_name = mc::control_mode_name(i);
        if (ImGui::Button(mode_name.c_str(), ImVec2(-1.0f, 0.0f)))
        {
          robot_system_ptr->control_mode_request.store(i);
          std::cout << "mode [ " << mode_name << "] is seleted" << std::endl;
        }
        ImGui::NextColumn();
      }
    }

    static void record_mode_selection(robot_system *robot_system_ptr)
    {
      const int state = robot_system_ptr->record_mode_state.load();
      if (state == mc::recording)
      {
        ImGui::Columns(1, "record mode");
        if (ImGui::Button("stop", ImVec2(-1.0f, 0.0f)))
        {
          robot_system_ptr->record_mode_state.store(mc::record_stop_requesting);
          std::cout << "request record stop" << std::endl;
        }
      }
      else if (state == mc::record_requesting)
      {
        ImGui::Columns(1, "record mode");
        ImGui::Text("Record pending");
        ImGui::NextColumn();
        ImGui::Columns(1);
        if (ImGui::Button("stop", ImVec2(-1.0f, 0.0f)))
        {
          robot_system_ptr->record_mode_state.store(mc::record_stop_requesting);
          std::cout << "request record stop" << std::endl;
        }
      }
      else
      {
        ImGui::Columns(1, "record mode");
        if (ImGui::Button("record", ImVec2(-1.0f, 0.0f)))
        {
          robot_system_ptr->record_mode_state.store(mc::record_requesting);
          std::cout << "request record start" << std::endl;
        }
      }
    }

    static void plot_state(robot_system *robot_system_ptr)
    {
      static std::vector<scrolling_buffer> sdata_vec(10);
      static float t = 0;
      static float history = 5.0f; // speed of the response

      t += ImGui::GetIO().DeltaTime;
      const auto &jts = robot_system_ptr->arms[0].joints; // arm1
      // Same channel pattern as the reference (leader / follower / arm),
      // here arm1's Joint1 / Joint2 / Joint3. "_cmd" is the held target angle.
      static int ch_a = 0;
      static int ch_b = 1;
      static int ch_c = 2;
      sdata_vec[0].add_point(t, x_res(ch_a));
      sdata_vec[1].add_point(t, f_dis(ch_a));
      sdata_vec[2].add_point(t, x_res(ch_b));
      sdata_vec[3].add_point(t, f_dis(ch_b));
      sdata_vec[4].add_point(t, x_cmd(ch_b));
      sdata_vec[5].add_point(t, x_res(ch_c));
      sdata_vec[6].add_point(t, f_dis(ch_c));
      sdata_vec[7].add_point(t, x_cmd(ch_c));

      ImPlot::SetNextPlotLimitsX(t - history, t + history, ImGuiCond_Always);
      ImPlot::SetNextPlotLimitsY(-3.5, 1.2);
      if (ImPlot::BeginPlot("position", "time[sec]", "x[rad] / f_dis[Nm]", ImVec2(-1, 500)))
      {
        static const char *labels[8] = {"joint1_x", "joint1_f_dis", "joint2_x", "joint2_f_dis",
                                        "joint2_x_cmd", "joint3_x", "joint3_f_dis", "joint3_x_cmd"};
        for (int k = 0; k < 8; ++k)
          ImPlot::PlotLine(labels[k], &sdata_vec[k].data[0].x, &sdata_vec[k].data[0].y,
                           sdata_vec[k].data.size(), sdata_vec[k].offset, 2 * sizeof(float));
        ImPlot::EndPlot();
      }
    }

#undef x_res
#undef dx_res
#undef x_cmd
#undef f_dis
#undef i_out
  };
} // namespace mc
#endif // MOTIONCONTROL_GUI_WIDGET_H
