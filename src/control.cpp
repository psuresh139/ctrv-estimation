#include "ctrv/core.hpp"
#include <Eigen/Cholesky>
#include <algorithm>
#include <cmath>
#include <stdexcept>
namespace ctrv {
std::vector<Gain> design(const std::vector<Reference> &path, double effort) {
  if (path.size() < 2 || !(effort > 0 && std::isfinite(effort)))
    throw std::invalid_argument("invalid horizon or input penalty");
  const Cov q = State(25, 25, 2, 25, 12).asDiagonal();
  const Eigen::Matrix2d r =
      (effort * Input(5, 50) + Input::Constant(1e-9)).asDiagonal();
  Cov p = q;
  std::vector<Gain> gains(path.size() - 1);
  for (size_t i = gains.size(); i-- > 0;) {
    const auto &[x, u] = path[i];
    const Cov a = jacobian(x, u);
    const InputMap b = input_jacobian(x, u);
    const Eigen::Matrix2d s = r + b.transpose() * p * b;
    Eigen::LLT<Eigen::Matrix2d> solver(s);
    if (solver.info() != Eigen::Success)
      throw std::runtime_error("Riccati solve failed");
    gains[i] = solver.solve(b.transpose() * p * a);
    const Cov next = q + a.transpose() * p * (a - b * gains[i]);
    p = .5 * (next + next.transpose());
    if (!p.allFinite())
      throw std::runtime_error("Riccati divergence");
  }
  return gains;
}
Input bound(Input u) {
  u[0] = std::clamp(u[0], -5., 3.);
  u[1] = std::clamp(u[1], -1.5, 1.5);
  return u;
}
Input command(const State &x, const Reference &ref, const Gain &gain) {
  return ref.u - gain * difference(x, ref.x);
}
Input limit(Input u, const Belief &b, double planned_speed,
            const Limits &limits, Noise noise) {
  u = bound(u);
  const double v = std::max(0., b.x[2]), w = b.x[4];
  // One standard deviation of speed and three of yaw rate, one step ahead.
  const double dv = std::sqrt(b.p(2, 2) + noise.accel * dt);
  const double dw = 3 * std::sqrt(b.p(4, 4) + noise.angular * dt);
  // Slow down first, so the yaw rate the tracker asks for fits under the
  // lateral limit. Slower than the plan, disturbances outrun the steering.
  double turn = std::min(std::abs(w + u[1] * dt), limits.yaw_rate);
  const double slow =
      std::max(limits.lateral / (turn + dw) - dv, std::min(4.5, planned_speed));
  u[0] = std::min(u[0], (std::min(slow, limits.speed - dv) - v) / dt);
  u[0] = bound(u)[0];
  const double next = std::max(0., v + u[0] * dt), rolling = std::max(.1, next);
  // Then hold back the yaw rate that still does not fit.
  const double ratio = rolling / limits.wheelbase;
  turn = std::min(limits.yaw_rate, limits.lateral / std::max(.1, next + dv));
  turn = std::min(std::max(0., turn - dw), ratio * std::tan(limits.steering));
  double target = std::clamp(w + u[1] * dt, -turn, turn);
  // The steering actuator has the last word. The 10% covers estimate error.
  const double angle = std::atan(limits.wheelbase * w / std::max(.1, v));
  const double turned = .9 * limits.steering_rate * dt;
  const auto reachable = [&](double steering) {
    return ratio * std::tan(std::clamp(steering, -1.5, 1.5));
  };
  target =
      std::clamp(target, reachable(angle - turned), reachable(angle + turned));
  u[1] = (target - w) / dt;
  return bound(u);
}
} // namespace ctrv
