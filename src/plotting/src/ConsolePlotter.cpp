#include "../include/sim/plotting/ConsolePlotter.hpp"

#include <algorithm>
#include <cmath>
#include <iomanip>
#include <iostream>

using namespace std;
using namespace sim::plotting;

ConsolePlotter::ConsolePlotter(int width, int history)
    : width_(width), history_(history) {}

void ConsolePlotter::update(double value) {
  values_.push_back(value);
  if (static_cast<int>(values_.size()) > history_) {
    values_.pop_front();
  }

  if (auto_scale_ && !values_.empty()) {
    running_min_ = *min_element(values_.begin(), values_.end());
    running_max_ = *max_element(values_.begin(), values_.end());
    double span = running_max_ - running_min_;
    if (span < 0.01) {
      span = 0.01;
    }
    running_min_ -= 0.05 * span;
    running_max_ += 0.05 * span;
  }
}

char ConsolePlotter::height_to_char(double h) const {
  const char levels[] = {' ', '.', ':', '-', '=', '+', '*', '#', '@', '%'};
  int idx = static_cast<int>(h * 0.9 + 0.5);
  if (idx < 0) {
    idx = 0;
  }
  if (idx > 9) {
    idx = 9;
  }
  return levels[idx];
}

void ConsolePlotter::draw(const string &label, double min_val, double max_val) {
  double lo = min_val;
  double hi = max_val;

  if (auto_scale_) {
    lo = running_min_;
    hi = running_max_;
  } else {
    lo = min_val_;
    hi = max_val_;
  }

  double span = hi - lo;
  if (span < 0.001) {
    span = 0.001;
  }

  string line;
  line.reserve(width_);
  int n = static_cast<int>(values_.size());
  int step = max(1, n / width_);
  int idx = 0;
  for (int i = 0; i < width_ && idx < n; ++i, idx += step) {
    double v = values_[static_cast<size_t>(idx)];
    double h = (v - lo) / span;
    line.push_back(height_to_char(h));
  }

  double current = values_.empty() ? 0.0 : values_.back();
  std::cout << "\r" << std::left << std::setw(20) << label << " [" << line
            << "] " << std::fixed << std::setprecision(3) << std::setw(8)
            << current << " (" << std::setw(7) << lo << " to " << std::setw(7)
            << hi << ")" << std::flush;
}
