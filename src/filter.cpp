#include "ctrv/core.hpp"
#include <Eigen/Cholesky>
#include <Eigen/Eigenvalues>
#include <limits>
#include <stdexcept>
namespace ctrv {
namespace {
Cov stabilize(const Cov &m) {
  const Cov p = (m + m.transpose()) * .5;
  if (!p.allFinite())
    throw std::runtime_error("nonfinite covariance");
  constexpr double floor = 1e-9;
  if ((p - floor * Cov::Identity()).llt().info() == Eigen::Success)
    return p;
  Eigen::SelfAdjointEigenSolver<Cov> eig(p);
  if (eig.info() != Eigen::Success)
    throw std::runtime_error("covariance decomposition failed");
  return eig.eigenvectors() * eig.eigenvalues().cwiseMax(floor).asDiagonal() *
         eig.eigenvectors().transpose();
}
Innovation correct(Belief &b, const Eigen::MatrixXd &h,
                   const Eigen::MatrixXd &r, const Eigen::VectorXd &residual,
                   bool gated) {
  const int m = int(residual.size());
  const Eigen::MatrixXd ph = b.p * h.transpose();
  Eigen::LLT<Eigen::MatrixXd> solve(h * ph + r);
  if (solve.info() != Eigen::Success)
    throw std::runtime_error("innovation covariance failed");
  double nis = residual.dot(solve.solve(residual));
  if (!std::isfinite(nis))
    throw std::runtime_error("nonfinite innovation");
  constexpr double critical[] = {0, 6.6348966010212145, 9.21034037197618,
                                 11.344866730144373};
  if (gated && nis > critical[m])
    return {nis, m, true};
  const Eigen::MatrixXd k = solve.solve(ph.transpose()).transpose();
  b.x += k * residual;
  b.x[3] = wrap(b.x[3]);
  const Cov ikh = Cov::Identity() - k * h;
  b.p = stabilize(ikh * b.p * ikh.transpose() + k * r * k.transpose());
  return {nis, m, false};
}
} // namespace
Belief initial(const State &x) {
  State mean = x + State(2, 2, .5, .1, .05);
  mean[3] = wrap(mean[3]);
  return {mean, State(5, 5, 1, heading_sd, pi / 180)
                    .array()
                    .square()
                    .matrix()
                    .asDiagonal()};
}
Belief predict(const Belief &b, const Input &u, Method method, Noise noise) {
  const Cov l = noise_factor(b.x[3], noise);
  Cov p = l * l.transpose();
  State mean = step(b.x, u);
  if (method == Method::EKF) {
    const Cov f = jacobian(b.x, u);
    p += f * b.p * f.transpose();
  } else {
    // Scaled UKF, alpha=.1 beta=2 kappa=0. Accumulate around the central point.
    constexpr double spread = .05, w = .5 / spread, w0 = 1. - 10 * w;
    Eigen::LLT<Cov> chol(spread * stabilize(b.p));
    if (chol.info() != Eigen::Success)
      throw std::runtime_error("sigma point factorization failed");
    const Cov root = chol.matrixL();
    State sigma[11];
    sigma[0] = mean;
    State offset = State::Zero();
    for (int i = 0; i < 5; i++) {
      sigma[1 + i] = step(b.x + root.col(i), u);
      sigma[6 + i] = step(b.x - root.col(i), u);
      offset +=
          w * (difference(sigma[1 + i], mean) + difference(sigma[6 + i], mean));
    }
    mean += offset;
    mean[3] = wrap(mean[3]);
    for (int j = 0; j < 11; j++) {
      const State d = difference(sigma[j], mean);
      p += (j ? w : w0 + 2.99) * d * d.transpose();
    }
  }
  return {mean, stabilize(p)};
}
Innovation update(Belief &b, const Observation &obs, bool gated) {
  // Selector rows and independent measurement errors; gate the whole
  // observation.
  int m = 2 * int(obs.gps) + int(obs.compass);
  if (!m)
    return {std::numeric_limits<double>::quiet_NaN(), 0, false};
  Eigen::MatrixXd h = Eigen::MatrixXd::Zero(m, 5);
  Eigen::MatrixXd r = Eigen::MatrixXd::Identity(m, m);
  Eigen::VectorXd residual(m);
  if (obs.gps) {
    h(0, 0) = h(1, 1) = 1;
    residual.head<2>() = obs.z.head<2>() - b.x.head<2>();
  }
  if (obs.compass) {
    h(m - 1, 3) = 1;
    r(m - 1, m - 1) = heading_sd * heading_sd;
    residual[m - 1] = wrap(obs.z[2] - b.x[3]);
  }
  return correct(b, h, r, residual, gated);
}
void update_odometry(Belief &b, const Eigen::Vector2d &z) {
  Eigen::MatrixXd h = Eigen::MatrixXd::Zero(2, 5);
  h(0, 2) = h(1, 4) = 1;
  const Eigen::MatrixXd r =
      Eigen::Vector2d(speed_sd * speed_sd, yaw_rate_sd * yaw_rate_sd)
          .asDiagonal();
  correct(b, h, r, z - Eigen::Vector2d(b.x[2], b.x[4]), false);
}
} // namespace ctrv
