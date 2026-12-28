#include "ctrv/core.hpp"
#include <algorithm>
#include <cmath>
#include <cstdio>
#include <limits>
#include <stdexcept>
using namespace ctrv;
namespace {
template <class Function> int checked(char *message, Function fn) noexcept {
  try {
    fn();
    return 0;
  } catch (const std::exception &e) {
    std::snprintf(message, 256, "%s", e.what());
    return 1;
  } catch (...) {
    std::snprintf(message, 256, "unexpected C++ failure");
    return 1;
  }
}
using RowGain = Eigen::Matrix<double, 2, 5, Eigen::RowMajor>;
using RowCov = Eigen::Matrix<double, 5, 5, Eigen::RowMajor>;
Reference unpack(const double *row) {
  return {Eigen::Map<const State>(row), Eigen::Map<const Input>(row + 5)};
}
// Shared by the simulator and by recorded-input replay, so both run the same
// filter. Trusted odometry comes first, before anything is gated.
Innovation advance(Belief &belief, const Input &u, const Observation &obs,
                   const double *odometry, int ukf, int gated) {
  belief = predict(belief, u, ukf ? Method::UKF : Method::EKF);
  if (odometry)
    update_odometry(belief, Eigen::Map<const Eigen::Vector2d>(odometry));
  if (gated != 2 || !obs.compass)
    return update(belief, obs, gated != 0);
  // Only GPS is exposed to gross faults in the experiment. Condition on
  // heading first, then test GPS against the resulting posterior.
  Innovation diag = update(belief, {obs.z, false, true}, false);
  if (obs.gps) {
    const auto gps = update(belief, {obs.z, true, false}, true);
    diag.nis += gps.nis;
    diag.dof += gps.dof;
    diag.rejected = gps.rejected;
  }
  return diag;
}
} // namespace
// Small row-major double ABI. Python checks buffer dimensions, owns memory and
// releases the GIL.
extern "C" int ctrv_design(int n, const double *path, double effort,
                           double *out, char *message) {
  return checked(message, [&] {
    std::vector<Reference> ref;
    for (int i = 0; i <= n; i++)
      ref.push_back(unpack(path + 7 * i));
    auto gains = design(ref, effort);
    for (int i = 0; i < n; i++)
      Eigen::Map<RowGain>(out + 10 * i) = gains[i];
  });
}
// draw columns: 5 process normals (or realized increments), 3 sensor errors,
// GPS and heading availability. Twelve columns instead of ten add wheel-speed
// and gyro errors. Replay commands use true feedback to hold truth and
// observations fixed across all shadow filters.
extern "C" int ctrv_simulate(int n, int columns, const double *path,
                             const double *gains, const double *draws, int ukf,
                             int gated, int limited, int replay, int increments,
                             double *out, char *message) {
  return checked(message, [&] {
    if (n <= 0 || (columns != 10 && columns != 12))
      throw std::invalid_argument("invalid simulation size");
    const double missing = std::numeric_limits<double>::quiet_NaN();
    State truth = unpack(path).x;
    Belief belief = initial(truth);
    for (int i = 0; i < n; i++, draws += columns, out += 47) {
      const auto ref = unpack(path + 7 * i);
      const Belief known = replay ? Belief{truth, Cov::Zero()} : belief;
      const Input raw =
          command(known.x, ref, Eigen::Map<const RowGain>(gains + 10 * i));
      const Input u = limited
                          ? limit(raw, known, unpack(path + 7 * (i + 1)).x[2])
                          : bound(raw);
      State w = Eigen::Map<const State>(draws);
      if (!increments)
        w = noise_factor(truth[3]) * w;
      truth = step(truth, u) + w;
      truth[2] = std::max(0., truth[2]);
      truth[3] = wrap(truth[3]);
      Observation obs{
          {truth[0] + draws[5], truth[1] + draws[6], wrap(truth[3] + draws[7])},
          draws[8] != 0,
          draws[9] != 0};
      Eigen::Vector2d odometry(missing, missing);
      if (columns == 12)
        odometry = {truth[2] + draws[10], truth[4] + draws[11]};
      const Innovation diag =
          advance(belief, u, obs, columns == 12 ? odometry.data() : nullptr,
                  ukf, gated);
      if (!truth.allFinite() || !belief.x.allFinite() || !raw.allFinite())
        throw std::runtime_error("nonfinite rollout");
      Eigen::Map<State>(out + 0) = truth;
      Eigen::Map<State>(out + 5) = belief.x;
      Eigen::Map<RowCov>(out + 10) = belief.p;
      Eigen::Map<Input>(out + 35) = u;
      Eigen::Map<Input>(out + 37) = raw;
      out[39] = diag.nis;
      out[40] = diag.dof;
      out[41] = diag.rejected;
      out[42] = obs.gps ? obs.z[0] : missing;
      out[43] = obs.gps ? obs.z[1] : missing;
      out[44] = obs.compass ? obs.z[2] : missing;
      Eigen::Map<Eigen::Vector2d>(out + 45) = odometry;
    }
  });
}
// Run one filter over recorded commands and observations. Rows of z are x, y,
// heading, speed and yaw rate, with NaN for a missing sensor.
extern "C" int ctrv_filter(int n, const double *start, const double *u,
                           const double *z, int ukf, int gated, double *out,
                           char *message) {
  return checked(message, [&] {
    Belief belief = initial(Eigen::Map<const State>(start));
    for (int i = 0; i < n; i++, u += 2, z += 5, out += 33) {
      const Observation obs{Eigen::Map<const Eigen::Vector3d>(z),
                            !std::isnan(z[0]), !std::isnan(z[2])};
      const Innovation diag =
          advance(belief, Eigen::Map<const Input>(u), obs,
                  std::isnan(z[3]) ? nullptr : z + 3, ukf, gated);
      Eigen::Map<State>(out + 0) = belief.x;
      Eigen::Map<RowCov>(out + 5) = belief.p;
      out[30] = diag.nis;
      out[31] = diag.dof;
      out[32] = diag.rejected;
    }
  });
}
