#ifndef MOTIONCONTROL_LAYOUT_H
#define MOTIONCONTROL_LAYOUT_H
// Widget placement on a grid, read from config/layout.json (same file and
// meaning as the reference). Parsed without boost: only the "grid" sizes and
// the "widget" array entries (name, top_left, bottom_right, in that order).
#include <fstream>
#include <iostream>
#include <regex>
#include <sstream>
#include <string>
#include <unordered_map>
#include <vector>
#include "imgui.h"

using Vec = ImVec2;

namespace mc
{
  struct widget_layout
  {
    std::vector<int> top_left;
    std::vector<int> bottom_right;
  };

  class layout
  {
  public:
    explicit layout(const char *layout_file)
    {
      std::ifstream f(layout_file);
      if (!f)
      {
        std::cerr << "Cannot open layout file " << layout_file << "\n";
        error();
        return;
      }
      std::stringstream ss;
      ss << f.rdbuf();
      const std::string text = ss.str();
      std::cout << "Start to read layout json file" << std::endl;

      std::smatch m;
      if (std::regex_search(text, m, std::regex(R"("col_size"\s*:\s*(\d+))")))
        col_size_ = std::stoi(m[1]);
      else
        error();
      if (std::regex_search(text, m, std::regex(R"("row_size"\s*:\s*(\d+))")))
        row_size_ = std::stoi(m[1]);
      else
        error();

      const auto widget_pos = text.find("\"widget\"");
      if (widget_pos == std::string::npos)
      {
        error();
        return;
      }
      const std::string widgets = text.substr(widget_pos);
      const std::regex entry(
          R"re(\{\s*"name"\s*:\s*"([^"]+)"\s*,\s*"top_left"\s*:\s*\[\s*(\d+)\s*,\s*(\d+)\s*\]\s*,)re"
          R"re(\s*"bottom_right"\s*:\s*\[\s*(\d+)\s*,\s*(\d+)\s*\]\s*\})re");
      for (std::sregex_iterator it(widgets.begin(), widgets.end(), entry), end; it != end; ++it)
      {
        const auto &w = *it;
        widgets_[w[1]] = {{std::stoi(w[2]), std::stoi(w[3])}, {std::stoi(w[4]), std::stoi(w[5])}};
      }
      std::cout << "finish to read layout json file" << std::endl;
    }

    Vec get_position(int width, int height, const char *key)
    {
      int x(DEFAULT_X_), y(DEFAULT_Y_);
      if (widgets_.count(key) != 0)
      {
        int dw = width / col_size_;
        int dh = height / row_size_;
        x = dw * widgets_[key].top_left[0];
        y = dh * widgets_[key].top_left[1];
      }
      return Vec(x, y);
    }

    Vec get_size(int width, int height, const char *key)
    {
      int w(DEFAULT_W_), h(DEFAULT_H_);
      if (widgets_.count(key) != 0)
      {
        int dw = width / col_size_;
        int dh = height / row_size_;
        w = dw * (widgets_[key].bottom_right[0] - widgets_[key].top_left[0] + 1);
        h = dh * (widgets_[key].bottom_right[1] - widgets_[key].top_left[1] + 1);
      }
      return Vec(w, h);
    }

  private:
    std::unordered_map<std::string, widget_layout> widgets_;
    int col_size_ = 1;
    int row_size_ = 1;
    const int DEFAULT_H_ = 100;
    const int DEFAULT_W_ = 100;
    const int DEFAULT_X_ = 100;
    const int DEFAULT_Y_ = 100;

    void error()
    {
      std::cerr << "Error:" << std::endl;
      std::cerr << "\t error in layout configuration" << std::endl;
      std::cerr << "\t maybe you should check your json file for layout" << std::endl;
    }
  };
} // namespace mc
#endif // MOTIONCONTROL_LAYOUT_H
