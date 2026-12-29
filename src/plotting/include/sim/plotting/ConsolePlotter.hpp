#pragma once

#include <deque>
#include <string>
#include <vector>

using namespace std;

namespace sim::plotting {
class ConsolePlotter {
public:
  ConsolePlotter(int width = 40, int history = 200);

  void update(double value);

  void draw(const string &label, double min_val = 0.0, double max_val = 1.0);

  void set_auto_scale(bool enable) { auto_scale_ = enable; }

  void set_range(double min_val, double max_val) {
    min_val_ = min_val;
    max_val_ = max_val;
    auto_scale_ = false;
  }

private:
  int width_;
  int history_;
  deque<double> values_;
  double min_val_ = 0.0;
  double max_val_ = 1.0;
  bool auto_scale_ = true;
  double running_min_ = 0.0;
  double running_max_ = 1.0;

  char height_to_char(double h) const;
};
} // namespace sim::plotting