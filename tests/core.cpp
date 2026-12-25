#include "ctrv/core.hpp"
#include <Eigen/Cholesky>
#include <iostream>
#include <stdexcept>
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
