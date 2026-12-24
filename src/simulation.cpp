#include "ctrv/core.hpp"
#include <algorithm>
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
// GPS and heading availability. Replay commands use true feedback to hold
// truth and observations fixed across all shadow filters.
extern "C" int ctrv_simulate(int n, const double *path, const double *gains,
                             const double *draws, int ukf, int gated,
                             int replay, int increments, double *out,
                             char *message) {
  return checked(message, [&] {
    if (n <= 0)
      throw std::invalid_argument("empty simulation");
    State truth = unpack(path).x;
    Belief belief = initial(truth);
    for (int i = 0; i < n; i++, draws += 10, out += 45) {
      const auto ref = unpack(path + 7 * i);
      const Input raw = command(replay ? truth : belief.x, ref,
                                Eigen::Map<const RowGain>(gains + 10 * i));
      const Input u = bound(raw);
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
      belief = predict(belief, u, ukf ? Method::UKF : Method::EKF);
      Innovation diag{};
      if (gated == 2 && obs.compass) {
        // Only GPS is exposed to gross faults in the experiment. Condition
        // on heading first, then test GPS against the resulting posterior.
        diag = update(belief, {obs.z, false, true}, false);
        if (obs.gps) {
          const auto gps = update(belief, {obs.z, true, false}, true);
          diag.nis += gps.nis;
          diag.dof += gps.dof;
          diag.rejected = gps.rejected;
        }
      } else {
        diag = update(belief, obs, gated != 0);
      }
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
      const double missing = std::numeric_limits<double>::quiet_NaN();
      out[42] = obs.gps ? obs.z[0] : missing;
      out[43] = obs.gps ? obs.z[1] : missing;
      out[44] = obs.compass ? obs.z[2] : missing;
    }
  });
}
