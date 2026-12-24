#include "ctrv/core.hpp"
#include <Eigen/Cholesky>
#include <algorithm>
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
} // namespace ctrv
