#pragma once

#include <mutex>
#include <string>
#include <unordered_map>

using namespace std;

namespace sim::plotting {
class LiveValues {
public:
  static LiveValues &instance();

  void set(const string &name, double value);

  double get(const string &name, double default_value = 0.0) const;

private:
  mutable mutex mutex_;
  unordered_map<string, double> values_;
};
} // namespace sim::plotting
