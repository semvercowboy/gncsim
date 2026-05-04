#pragma once
#include <array>
#include <iostream>
#include <stdexcept>

using namespace std;

#define MAX_FORCE 100000.0
#define MIN_MASS  0.001

namespace dynamics {

struct State {
    double x, y, z;     // NED position (m)
    double vx, vy, vz;  // NED velocity (m/s)
};

struct Forces {
    double fx, fy, fz;  // NED forces (N)
};

class state_helper {
 public:
  state_helper(double initial_value) : value_(initial_value) {}
  double get() const { return value_; }
  void set(double v) { value_ = v; }

 private:
  double value_;
};

State propagate(const State& s, const Forces& f, double mass, double dt);

double speed(const State& s);
double downrange(const State& s);
double altitude(const State& s);

}
