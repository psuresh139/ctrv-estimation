#pragma once
#include <Eigen/Core>
#include <vector>
namespace ctrv {
using State = Eigen::Matrix<double, 5, 1>; // x, y, speed, heading, yaw rate
using Input = Eigen::Vector2d;             // acceleration, yaw acceleration
using Cov = Eigen::Matrix<double, 5, 5>;
using Gain = Eigen::Matrix<double, 2, 5>;
using InputMap = Eigen::Matrix<double, 5, 2>;
constexpr double pi = 3.14159265358979323846;
constexpr double dt = .1;
constexpr double heading_sd = 5 * pi / 180;
struct Reference {
  State x;
  Input u;
};
struct Belief {
  State x;
  Cov p;
};
struct Noise {
  double accel = 2., angular = .05;
};
enum class Method { EKF, UKF };
struct Observation {
  Eigen::Vector3d z; // x, y, heading
  bool gps, compass;
};
struct Innovation {
  double nis;
  int dof;
  bool rejected;
};
double wrap(double a);
State difference(State a, const State &b);
State step(const State &x, const Input &u, double h = dt);
Cov jacobian(const State &x, const Input &u);
InputMap input_jacobian(const State &x, const Input &u);
Cov noise_factor(double heading, Noise noise = {});
Belief initial(const State &x);
Belief predict(const Belief &b, const Input &u, Method method,
               Noise noise = {});
Innovation update(Belief &b, const Observation &obs, bool gated);
std::vector<Gain> design(const std::vector<Reference> &path, double effort = 1);
Input bound(Input u);
Input command(const State &x, const Reference &ref, const Gain &gain);
} // namespace ctrv
