#include "ctrv/core.hpp"
#include <Eigen/Cholesky>
#include <algorithm>
#include <cmath>
#include <iostream>
#include <stdexcept>
#include <utility>
using namespace ctrv;
void check(bool yes, const char *why) {
  if (!yes)
    throw std::runtime_error(why);
}
int main() {
  State x(0, 0, 10, 0, 0);
  check(wrap(pi) == -pi && wrap(-pi) == -pi, "angle");
  check(std::abs(step(x, Input(2, 0))[0] - 1.01) < 1e-12, "straight");
  x[2] = .2;
  auto stop = step(x, Input(-4, 0));
  check(std::abs(stop[0] - .005) < 1e-12 && stop[2] == 0 &&
            std::abs(step(x, Input(-4, 1))[3] - .005) < 1e-12,
        "stop");
  x[2] = 10;
  x[3] = pi - 1e-8;
  check(std::abs(jacobian(x, Input::Zero())(3, 3) - 1) < 1e-8,
        "angle jacobian");
  // Exact derivatives against finite differences: cruising, turning while
  // braking, stopping within the step, and an estimate just below zero speed.
  for (const auto &[from, input] :
       {std::pair{State(1, 2, 9, .4, .3), Input(1, .5)},
        {State(1, 2, 4, -2, -.5), Input(-4, 1)},
        {State(1, 2, .2, 1, .4), Input(-4, 1)},
        {State(1, 2, -.1, 1, .4), Input(3, -1)}}) {
    constexpr double h = 1e-5;
    const Cov a = jacobian(from, input);
    const InputMap b = input_jacobian(from, input);
    for (int j = 0; j < 5; j++) {
      const State d = h * State::Unit(j);
      check((a.col(j) -
             difference(step(from + d, input), step(from - d, input)) / (2 * h))
                    .norm() < 2e-6,
            "state derivative");
    }
    for (int j = 0; j < 2; j++) {
      const Input d = h * Input::Unit(j);
      check((b.col(j) -
             difference(step(from, input + d), step(from, input - d)) / (2 * h))
                    .norm() < 2e-6,
            "input derivative");
    }
  }
  auto b = initial(x);
  b.x = x;
  auto diag = update(b, {{0, 0, -pi + .01}, false, true}, true);
  check(diag.dof == 1 && !diag.rejected && diag.nis < .01,
        "wrapped measurement");
  auto old = b;
  check(update(b, {{100, 100, 0}, true, false}, true).rejected &&
            b.p == old.p && b.x == old.x,
        "reject");
  check(std::isnan(update(b, {{0, 0, 0}, false, false}, true).nis) &&
            b.x == old.x,
        "missing");
  for (auto m : {Method::EKF, Method::UKF}) {
    auto y = predict(b, Input::Zero(), m);
    check(y.p.llt().info() == Eigen::Success, "covariance");
  }
  check(bound(Input(-10, 5)) == Input(-5, 1.5), "bounds");
  auto sharper = b;
  update_odometry(sharper, {10, 0});
  check(sharper.p(2, 2) < speed_sd * speed_sd &&
            sharper.p(4, 4) < yaw_rate_sd * yaw_rate_sd,
        "odometry");
  // From any state already inside the limits, a limited command must keep the
  // disturbance-free next state inside them, whatever the tracker asks for.
  const Limits limits;
  const auto wheel = [&](const State &s) {
    return std::atan(limits.wheelbase * s[4] / std::max(.1, s[2]));
  };
  for (double v = 0; v <= limits.speed; v += .25)
    for (double w = -.6; w <= .6; w += .05)
      for (double accel : {-9., 0., 9.})
        for (double turn : {-9., 0., 9.}) {
          const State now(0, 0, v, 0, w);
          if (std::abs(v * w) > limits.lateral ||
              std::abs(wheel(now)) > limits.steering)
            continue;
          const Input u =
              limit(Input(accel, turn), {now, Cov::Zero()}, v, limits);
          const State next = step(now, u);
          const double change = std::abs(wheel(next) - wheel(now)) / dt;
          check(bound(u) == u && next[2] <= limits.speed &&
                    change <= limits.steering_rate + 1e-9,
                "limited command");
          // The steering actuator can only move so far in one step, so a state
          // near a limit may take several steps to regain its margin.
          check(std::abs(next[4]) <= std::max(limits.yaw_rate, std::abs(w)) &&
                    std::abs(next[2] * next[4]) <=
                        std::max(limits.lateral, std::abs(v * w)) + 1e-9,
                "limited state");
        }
  auto k = design({{x, Input::Zero()}, {x, Input::Zero()}});
  const auto a = jacobian(x, Input::Zero());
  const auto g = input_jacobian(x, Input::Zero());
  Cov q = State(25, 25, 2, 25, 12).asDiagonal();
  Eigen::Matrix2d r = Input(5 + 1e-9, 50 + 1e-9).asDiagonal();
  check(((r + g.transpose() * q * g) * k.at(0) - g.transpose() * q * a).norm() <
            1e-12,
        "stationarity");
  std::cout << "All core checks passed\n";
}
