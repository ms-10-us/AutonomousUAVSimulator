#include "../include/sim/plotting/LiveValues.hpp"
#include <mutex>

using namespace sim::plotting;

LiveValues &LiveValues::instance() {
  static LiveValues lv;
  return lv;
}

void LiveValues::set(const string &name, double value) {
  lock_guard<mutex> lock(mutex_);
  values_[name] = value;
}

double LiveValues::get(const string &name, double default_value) const {
  lock_guard<mutex> lock(mutex_);
  auto it = values_.find(name);
  if (it != values_.end()) {
    return it->second;
  }

  return default_value;
}
