// Fixed-default 10 Hz bicycle command moments. Double precision throughout.
// The 20 stages take separate, already constructed reference states. No time
// dependency is broken within a trajectory. Final diffusion is added on host.
#include <cmath>
#include <cstdio>
#include <cuda_runtime.h>
#include <omp.h>
#include <stdexcept>

namespace {
constexpr double pi = 3.14159265358979323846;
constexpr double steer = 35 * pi / 180, rate = pi / 4;
struct State {
  double q[8];
};
struct Force {
  double x, y;
};
__device__ double clip(double x, double lo, double hi) {
  return fmin(fmax(x, lo), hi);
}
__device__ double angle(double x) {
  double r = fmod(x + pi, 2 * pi);
  return (r < 0 ? r + 2 * pi : r) - pi;
}
__device__ Force axle(double vx, double vy, double a, double delta, double w,
                      double mu) {
  const double budget = mu * 1500. * 9.81 * w;
  double fx = clip(1500. * a * w, -budget, budget);
  // Factoring the difference of squares keeps residual grip exactly zero
  // at saturation, including when CUDA contracts a multiply and subtract.
  double avail = sqrt((budget - fabs(fx)) * (budget + fabs(fx)));
  double slip = delta - atan2(vy, sqrt(vx * vx + .25));
  double v2 = vx * vx + vy * vy;
  return {fx, sqrt(v2 / (v2 + .25)) * avail *
                  tanh(80000. * slip / fmax(avail, 1.e-9))};
}
__device__ State derivative(const State &s, double acc, double steering,
                            double mu) {
  const double *x = s.q;
  double vx = fmax(0., x[2]), r = x[4], vy = x[5], delta = x[7];
  double a = vx <= 0 ? fmax(0., x[6]) : x[6];
  auto f = axle(vx, vy + 1.2 * r, a, delta, 1.5 / 2.7, mu);
  auto b = axle(vx, vy - 1.5 * r, a, 0., 1.2 / 2.7, mu);
  double sn, cs, sp, cp;
  sincos(delta, &sn, &cs);
  sincos(x[3], &sp, &cp);
  double fy = f.y * cs + f.x * sn;
  double fx = f.x * cs - f.y * sn + b.x;
  double dv = fx / 1500. - .35 * vx * vx / 1500. + r * vy;
  return {{vx * cp - vy * sp, vx * sp + vy * cp, vx > 0 ? dv : fmax(0., dv), r,
           (1.2 * fy - 1.5 * b.y) / 2500., (fy + b.y) / 1500. - r * vx,
           clip((acc - x[6]) / .25, -10., 10.),
           clip((steering - delta) / .15, -rate, rate)}};
}
__device__ State add(State x, double h, const State &k) {
#pragma unroll
  for (int j = 0; j < 8; ++j)
    x.q[j] += h * k.q[j];
  return x;
}
__device__ State advance(State x, double acc, double steering, double mu) {
  acc = clip(acc, -5., 3.);
  steering = clip(steering, -steer, steer);
#pragma unroll 1
  for (int i = 0; i < 10; ++i) {
    State a = derivative(x, acc, steering, mu);
    State b = derivative(add(x, .005, a), acc, steering, mu);
    State c = derivative(add(x, .005, b), acc, steering, mu);
    State d = derivative(add(x, .01, c), acc, steering, mu);
#pragma unroll
    for (int j = 0; j < 8; ++j)
      x.q[j] += .01 * (a.q[j] + 2 * b.q[j] + 2 * c.q[j] + d.q[j]) / 6.;
    x.q[2] = fmax(0., x.q[2]);
    x.q[3] = angle(x.q[3]);
    x.q[6] = clip(x.q[6], -5., 3.);
    x.q[7] = clip(x.q[7], -steer, steer);
  }
  return x;
}

__constant__ double rule[81 * 3];
__global__ void moments(const State *states, const double *commands, double mu,
                        double *means, double *covs) {
  int i = blockIdx.x, j = threadIdx.x;
  __shared__ double y[8][83], mean[8];
  // Lanes 0..80 compute noisy states and lane 81 computes the nominal.
  if (j < 82) {
    double a = commands[2 * i], b = commands[2 * i + 1];
    if (j < 81) {
      a += rule[3 * j];
      b += rule[3 * j + 1];
    }
    State s = advance(states[i], a, b, mu);
    for (int k = 0; k < 8; k++)
      y[k][j] = s.q[k];
  }
  __syncthreads();
  if (j < 81) {
    for (int k = 0; k < 8; k++)
      y[k][j] -= y[k][81];
    y[3][j] = angle(y[3][j]);
  }
  __syncthreads();
  if (j < 8) {
    double sum = 0.;
    for (int k = 0; k < 81; k++)
      sum += rule[3 * k + 2] * y[j][k];
    mean[j] = sum;
    means[i * 8 + j] = sum;
  }
  __syncthreads();
  if (j < 64) {
    int r = j / 8, c = j % 8;
    double sum = 0.;
    for (int k = 0; k < 81; k++)
      sum += rule[3 * k + 2] * (y[r][k] - mean[r]) * (y[c][k] - mean[c]);
    covs[i * 64 + j] = sum;
  }
}
// One synchronous benchmark stream; allocate once for the largest horizon
// batch.
State *sx = nullptr;
double *su = nullptr, *sm = nullptr, *sc = nullptr;
cudaEvent_t start, stop;
int capacity = 0;
#define CHECK(x)                                                               \
  do {                                                                         \
    cudaError_t e = (x);                                                       \
    if (e != cudaSuccess) {                                                    \
      fprintf(stderr, "%s: %s\n", #x, cudaGetErrorString(e));                  \
      return int(e);                                                           \
    }                                                                          \
  } while (0)
} // namespace
extern "C" int setup_gpu(int n, const double *q) {
  if (n <= 0 || capacity)
    return -1;
  CHECK(cudaMalloc(&sx, n * sizeof(State)));
  CHECK(cudaMalloc(&su, n * 2 * sizeof(double)));
  CHECK(cudaMalloc(&sm, n * 8 * sizeof(double)));
  CHECK(cudaMalloc(&sc, n * 64 * sizeof(double)));
  CHECK(cudaMemcpyToSymbol(rule, q, 81 * 3 * sizeof(double)));
  CHECK(cudaEventCreate(&start));
  CHECK(cudaEventCreate(&stop));
  capacity = n;
  return 0;
}
extern "C" int gpu_batch(int n, const double *x, const double *u, double mu,
                         double *m, double *cov, float *ms) {
  if (n < 1 || n > capacity)
    return -1;
  CHECK(cudaMemcpy(sx, x, n * sizeof(State), cudaMemcpyHostToDevice));
  CHECK(cudaMemcpy(su, u, n * 2 * sizeof(double), cudaMemcpyHostToDevice));
  CHECK(cudaEventRecord(start));
  moments<<<n, 96>>>(sx, su, mu, sm, sc);
  CHECK(cudaGetLastError());
  CHECK(cudaEventRecord(stop));
  CHECK(cudaMemcpy(m, sm, n * 8 * sizeof(double), cudaMemcpyDeviceToHost));
  CHECK(cudaMemcpy(cov, sc, n * 64 * sizeof(double), cudaMemcpyDeviceToHost));
  CHECK(cudaEventSynchronize(stop));
  CHECK(cudaEventElapsedTime(ms, start, stop));
  return 0;
}
extern "C" int free_gpu() {
  CHECK(cudaFree(sx));
  CHECK(cudaFree(su));
  CHECK(cudaFree(sm));
  CHECK(cudaFree(sc));
  CHECK(cudaEventDestroy(start));
  CHECK(cudaEventDestroy(stop));
  capacity = 0;
  return 0;
}
extern "C" int bicycle_moments(int, const double *, const double *, double,
                               const double *, double *, double *);
extern "C" int cpu_batch(int n, const double *x, const double *u, double mu,
                         const double *q, double *m, double *cov, int workers) {
  int errors = 0;
#pragma omp parallel num_threads(workers) reduction(+ : errors)
  {
    const int w = omp_get_num_threads(), t = omp_get_thread_num();
    const int i = n * t / w, end = n * (t + 1) / w;
    if (w != workers)
      errors++;
    if (i < end)
      errors += bicycle_moments(end - i, x + 8 * i, u + 2 * i, mu, q, m + 8 * i,
                                cov + 64 * i);
  }
  return errors;
}
