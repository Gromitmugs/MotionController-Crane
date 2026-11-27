#include "gui.h"
#include <chrono>
#include <cstdio>
#include <thread>
#include <GL/gl3w.h>
#include <GLFW/glfw3.h>
#include "imgui.h"
#include "imgui_impl_glfw.h"
#include "imgui_impl_opengl3.h"
#include "implot.h"

static GLFWwindow *g_window = nullptr;

// Called by the "close" button widget
void mc::gui_request_close()
{
  if (g_window)
    glfwSetWindowShouldClose(g_window, GLFW_TRUE);
}

static void key_callback(GLFWwindow *window, int key, int scancode, int action, int mods)
{
  (void)scancode;
  (void)mods;
  if (key == GLFW_KEY_E && action == GLFW_PRESS)
    std::cout << "E key!!" << std::endl;
  if (key == GLFW_KEY_Q && action == GLFW_PRESS)
  {
    std::cout << "Q key!!" << std::endl;
    glfwSetWindowShouldClose(window, GL_TRUE);
    std::cout << "Close !!" << std::endl;
  }
}

static void framebuffer_size_callback(GLFWwindow *window, int width, int height)
{
  (void)window;
  glViewport(0, 0, width, height);
}

static void glfw_error_callback(int error, const char *description)
{
  std::fprintf(stderr, "GLFW error %d: %s\n", error, description);
}

static GLFWwindow *reset_and_open_window(const std::string &window_name)
{
  const char *glsl_version = "#version 130";
  glfwSetErrorCallback(glfw_error_callback);
  if (!glfwInit())
    return nullptr;

  glfwWindowHint(GLFW_CONTEXT_VERSION_MAJOR, 3);
  glfwWindowHint(GLFW_CONTEXT_VERSION_MINOR, 0);
  glfwWindowHint(GLFW_MAXIMIZED, GLFW_TRUE);
  // Window as large as the screen, like the reference
  const GLFWvidmode *mode = glfwGetVideoMode(glfwGetPrimaryMonitor());
  GLFWwindow *window = glfwCreateWindow(mode->width, mode->height, window_name.c_str(), nullptr, nullptr);
  if (window == nullptr)
  {
    glfwTerminate();
    return nullptr;
  }

  glfwMakeContextCurrent(window);
  glfwSwapInterval(1); // Enable vsync

  // 'q' closes the window
  glfwSetKeyCallback(window, key_callback);
  glfwSetFramebufferSizeCallback(window, framebuffer_size_callback);

  if (gl3wInit() != 0)
  {
    std::fprintf(stderr, "Failed to initialize OpenGL loader!\n");
    glfwDestroyWindow(window);
    glfwTerminate();
    return nullptr;
  }

  // Setup Dear ImGui context
  IMGUI_CHECKVERSION();
  ImGui::CreateContext();
  ImPlot::CreateContext();

  // Setup Dear ImGui style
  ImGui::StyleColorsDark();

  // Setup Platform/Renderer bindings
  ImGui_ImplGlfw_InitForOpenGL(window, true);
  ImGui_ImplOpenGL3_Init(glsl_version);

  // Scale with the OS display scaling (1.0 at 100%, i.e. same as the reference)
  float xscale = 1.0f, yscale = 1.0f;
  glfwGetWindowContentScale(window, &xscale, &yscale);
  if (xscale < 1.0f)
    xscale = 1.0f;
  ImGui::GetStyle().ScaleAllSizes(xscale);

  ImGuiIO &io = ImGui::GetIO();
  if (!io.Fonts->AddFontFromFileTTF(MC_CONFIG_DIR "/fonts/Roboto-Medium.ttf", 16.0f * xscale, nullptr))
    io.Fonts->AddFontDefault();
  return window;
}

static void clean_up_window(GLFWwindow *window)
{
  ImGui_ImplOpenGL3_Shutdown();
  ImGui_ImplGlfw_Shutdown();
  ImPlot::DestroyContext();
  ImGui::DestroyContext();

  glfwDestroyWindow(window);
  glfwTerminate();
}

int gui::draw(const std::atomic<bool> *stop_requested)
{
  window_ptr_ = reset_and_open_window(window_name_);
  if (window_ptr_ == nullptr)
    return FAIL;
  g_window = window_ptr_;

  while (!glfwWindowShouldClose(window_ptr_) && !(stop_requested && stop_requested->load()))
  {
    draw_windows();
    std::this_thread::sleep_for(std::chrono::milliseconds(SLEEP_MILLI_TIME));
  }
  clean_up_window(window_ptr_);
  window_ptr_ = nullptr;
  g_window = nullptr;
  return SUCCEESS;
}

void gui::show_widgets(const std::string &widget_name)
{
  IM_ASSERT(ImGui::GetCurrentContext() != NULL && "Missing dear imgui context. Refer to examples app!");
  ImGuiWindowFlags window_flags = 0;
  int width, height;

  glfwGetFramebufferSize(window_ptr_, &width, &height);
  ImGui::SetNextWindowPos(layout_.get_position(width, height, widget_name.c_str()));
  ImGui::SetNextWindowSize(layout_.get_size(width, height, widget_name.c_str()));
  if (!ImGui::Begin(widget_name.c_str(), &name_to_show_flag_and_widget[widget_name].first, window_flags))
  {
    ImGui::End();
    return;
  }
  name_to_show_flag_and_widget[widget_name].second(robot_system_ptr_);
  ImGui::End();
}

void gui::draw_windows()
{
  static ImVec4 clear_color(0.11f, 0.11f, 0.11f, 1.00f);
  glfwPollEvents();

  ImGui_ImplOpenGL3_NewFrame();
  ImGui_ImplGlfw_NewFrame();
  ImGui::NewFrame();

  for (auto &entry : name_to_show_flag_and_widget)
    if (entry.second.first)
      show_widgets(entry.first);

  ImGui::Render();
  int display_w, display_h;
  glfwGetFramebufferSize(window_ptr_, &display_w, &display_h);
  glViewport(0, 0, display_w, display_h);
  glClearColor(clear_color.x, clear_color.y, clear_color.z, clear_color.w);
  glClear(GL_COLOR_BUFFER_BIT);
  ImGui_ImplOpenGL3_RenderDrawData(ImGui::GetDrawData());
  glfwSwapBuffers(window_ptr_);
}
