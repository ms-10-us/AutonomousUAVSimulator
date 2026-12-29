#pragma once

#include <Eigen/Dense>
#include <Eigen/Geometry>
#include <fstream>
#include <iostream>
#include <map>
#include <memory>
#include <mutex>
#include <sstream>
#include <string>
#include <vector>

using namespace std;

namespace sim::plotting {
class Channel {
public:
  Channel(string name, string unit = "")
      : name_(move(name)), unit_(move(unit)) {}

  void push(double t, double value) {
    lock_guard<mutex> lock(mutex_);
    times_.push_back(t);
    times_.push_back(value);
  }

  const string &name() const { return name_; }

  const string &unit() const { return unit_; }

  size_t size() const { return times_.size(); }

  double time(size_t i) const { return times_[i]; }

  double value(size_t i) const { return values_[i]; }

  void write_csv(ostream &os) const;

private:
  string name_;
  string unit_;
  vector<double> times_;
  vector<double> values_;
  mutable mutex mutex_;
};

class DataLogger {
public:
  static DataLogger &instance();

  Channel &channel(const string &name, const string &unit = "");

  void log(const string &name, double t, double value, const string &uint = "");

  void flush(const string &dir = "./logs") const;

  void gnuplot_script(const string &script_path,
                      const vector<string> &channel_names,
                      const string &output_png = "plot.png") const;

  void clear();

private:
  DataLogger() = default;
  map<string, unique_ptr<Channel>> channels_;
  mutable mutex mutex_;
};

} // namespace sim::plotting
