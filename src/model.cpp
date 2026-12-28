#include "ctrv/core.hpp"
#include <algorithm>
#include <cmath>
#include <stdexcept>
namespace ctrv {
double wrap(double a) {
  double r = std::fmod(a + pi, 2 * pi);
  return (r < 0 ? r + 2 * pi : r) - pi;
}
State difference(State a, const State &b) {
  a -= b;
  a[3] = wrap(a[3]);
  return a;
}
namespace {
// Positive half of the 8-point Gauss-Legendre rule.
constexpr double nodes[] = {.1834346424956498, .525532409916329,
                            .7966664774136267, .9602898564975363};
constexpr double weights[] = {.362683783378362, .3137066458778873,
                              .2223810344533745, .1012285362903763};
// A braking vehicle moves only until it stops.
double moving(const State &x, const Input &u, double h) {
  return u[0] < 0 ? std::clamp(-x[2] / u[0], 0., h) : h;
}
} // namespace
State step(const State &x, const Input &u, double h) {
  if (!(h > 0 && std::isfinite(h)))
    throw std::invalid_argument("invalid timestep");
  const double duration = moving(x, u, h);
  State y = x;
  Input displacement = Input::Zero();
  for (int i = 0; i < 4; i++)
    for (int sign : {-1, 1}) {
      double t = duration * .5 * (1 + sign * nodes[i]);
      double psi = x[3] + x[4] * t + .5 * u[1] * t * t;
      displacement += weights[i] * std::max(0., x[2] + u[0] * t) *
                      Input(std::cos(psi), std::sin(psi));
    }
  y.head<2>() += .5 * duration * displacement;
  y[2] = std::max(0., x[2] + h * u[0]);
  y[3] = wrap(x[3] + h * x[4] + .5 * h * h * u[1]);
  y[4] += h * u[1];
  return y;
}
namespace {
// Exact derivatives of step() with respect to speed, heading, yaw rate and the
// two inputs. Finite differences lose about ten digits here, and the feedback
// loop amplifies what is lost. The stopping time also depends on speed, but
// speed is zero there, so it adds nothing.
struct Slopes {
  Eigen::Matrix<double, 2, 5> xy = Eigen::Matrix<double, 2, 5>::Zero();
  double rolling; // 0 if the vehicle is stopped at the end of the step
};
Slopes slopes(const State &x, const Input &u) {
  Slopes out;
  const double duration = moving(x, u, dt);
  for (int i = 0; i < 4; i++)
    for (int sign : {-1, 1}) {
      const double t = duration * .5 * (1 + sign * nodes[i]);
      const double speed = x[2] + u[0] * t;
      if (speed < 0) // an estimate can dip below zero; step() holds it still
        continue;
      const double psi = x[3] + x[4] * t + .5 * u[1] * t * t;
      const double w = .5 * duration * weights[i];
      const double travel = w * speed;
      const Input along(std::cos(psi), std::sin(psi));
      const Input across(-along[1], along[0]);
      out.xy.col(0) += w * along;
      out.xy.col(1) += travel * across;
      out.xy.col(2) += travel * t * across;
      out.xy.col(3) += w * t * along;
      out.xy.col(4) += .5 * travel * t * t * across;
    }
  out.rolling = x[2] + dt * u[0] >= 0;
  return out;
}
} // namespace
Cov jacobian(const State &x, const Input &u) {
  const Slopes s = slopes(x, u);
  Cov a = Cov::Identity();
  a.block<2, 3>(0, 2) = s.xy.leftCols<3>();
  a(2, 2) = s.rolling;
  a(3, 4) = dt;
  return a;
}
InputMap input_jacobian(const State &x, const Input &u) {
  const Slopes s = slopes(x, u);
  InputMap b = InputMap::Zero();
  b.topRows<2>() = s.xy.rightCols<2>();
  b(2, 0) = dt * s.rolling;
  b(3, 1) = .5 * dt * dt;
  b(4, 1) = dt;
  return b;
}
// Independent standard draws -> longitudinal CWNA pair, lateral floor, angular
// pair. A fixed body-frame factor avoids sign changes in numerical
// eigenvectors.
Cov noise_factor(double heading, Noise noise) {
  if (!(noise.accel >= 0 && noise.angular >= 0 &&
        std::isfinite(noise.accel + noise.angular)))
    throw std::invalid_argument("invalid PSD");
  Cov l = Cov::Zero();
  double a = std::sqrt(noise.accel * dt), b = std::sqrt(noise.angular * dt);
  double c = std::cos(heading), s = std::sin(heading);
  l(2, 0) = a;
  l(4, 3) = b;
  l.block<2, 1>(0, 0) = Input(c, s) * a * dt / 2;
  l.block<2, 1>(0, 1) = Input(c, s) * a * dt / std::sqrt(12.);
  l.block<2, 1>(0, 2) = Input(-s, c) * a * dt / std::sqrt(30.);
  l(3, 3) = b * dt / 2;
  l(3, 4) = b * dt / std::sqrt(12.);
  return l;
}
} // namespace ctrv
