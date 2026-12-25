#include "ctrv/bicycle.hpp"
#include "ctrv/core.hpp"
#include <algorithm>
#include <array>
#include <cmath>

namespace bicycle {
namespace {
constexpr double mass = 1500., lf = 1.2, lr = 1.5, steer = 35 * ctrv::pi / 180,
                 rate = ctrv::pi / 4;
struct Forces {
  double x, y;
};
Forces axle(double vx, double vy, double a, double angle, double weight,
            double mu) {
  double budget = mu * mass * 9.81 * weight;
  double fx = std::clamp(mass * a * weight, -budget, budget);
  double avail = std::sqrt(std::max(0., budget * budget - fx * fx));
  double slip = angle - std::atan2(vy, std::sqrt(vx * vx + .25));
  double speed2 = vx * vx + vy * vy;
  return {fx, std::sqrt(speed2 / (speed2 + .25)) * avail *
                  std::tanh(80000. * slip / std::max(avail, 1e-9))};
}
State derivative(const State &x, const Demand &target, double mu) {
  double vx = std::max(0., x[2]), r = x[4], vy = x[5], delta = x[7];
  double a = vx <= 0 ? std::max(0., x[6]) : x[6];
  auto f = axle(vx, vy + lf * r, a, delta, lr / (lf + lr), mu);
  auto b = axle(vx, vy - lr * r, a, 0., lf / (lf + lr), mu);
  double fy = f.y * std::cos(delta) + f.x * std::sin(delta);
  double fx = f.x * std::cos(delta) - f.y * std::sin(delta) + b.x;
  double dv = fx / mass - .35 * vx * vx / mass + r * vy;
  return State(vx * std::cos(x[3]) - vy * std::sin(x[3]),
               vx * std::sin(x[3]) + vy * std::cos(x[3]),
               vx > 0 ? dv : std::max(0., dv), r, (lf * fy - lr * b.y) / 2500.,
               (fy + b.y) / mass - r * vx,
               std::clamp((target[0] - x[6]) / .25, -10., 10.),
               std::clamp((target[1] - delta) / .15, -rate, rate));
}
} // namespace
State advance(State x, Demand demand, double mu) {
  demand[0] = std::clamp(demand[0], -5., 3.);
  demand[1] = std::clamp(demand[1], -steer, steer);
  constexpr double h = .01;
  for (int i = 0; i < 10; i++) {
    auto k1 = derivative(x, demand, mu);
    auto k2 = derivative(x + h * .5 * k1, demand, mu);
    auto k3 = derivative(x + h * .5 * k2, demand, mu);
    auto k4 = derivative(x + h * k3, demand, mu);
    x += h * (k1 + 2 * k2 + 2 * k3 + k4) / 6.;
    x[2] = std::max(0., x[2]);
    x[3] = ctrv::wrap(x[3]);
    x[6] = std::clamp(x[6], -5., 3.);
    x[7] = std::clamp(x[7], -steer, steer);
  }
  return x;
}
// Batch axis is independent. Each row owns 81 disturbed trajectories and
// one nominal trajectory. No dynamic allocations or solver calls per sample.
extern "C" int bicycle_moments(int count, const double *state,
                               const double *command, double mu,
                               const double *rule, double *means,
                               double *covs) noexcept {
  using Cov = Eigen::Matrix<double, 8, 8, Eigen::RowMajor>;
  for (int i = 0; i < count; i++) {
    const Eigen::Map<const State> x(state + 8 * i);
    const Eigen::Map<const Demand> u(command + 2 * i);
    const State nominal = advance(x, u, mu);
    std::array<State, 81> delta;
    Eigen::Map<State> mean(means + 8 * i);
    Eigen::Map<Cov> cov(covs + 64 * i);
    mean.setZero();
    cov.setZero();
    for (int j = 0; j < 81; j++) {
      const auto *q = rule + 3 * j;
      delta[j] = advance(x, u + Demand(q[0], q[1]), mu) - nominal;
      delta[j][3] = ctrv::wrap(delta[j][3]);
      mean += q[2] * delta[j];
    }
    for (int j = 0; j < 81; j++) {
      State d = delta[j] - mean;
      cov.noalias() += rule[3 * j + 2] * d * d.transpose();
    }
    if (!cov.allFinite() || !mean.allFinite())
      return 1;
  }
  return 0;
}
} // namespace bicycle
