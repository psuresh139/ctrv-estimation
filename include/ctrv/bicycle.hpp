#pragma once
#include <Eigen/Core>
namespace bicycle {
// x, y, body vx, heading, yaw rate, body vy, actual acceleration and steering.
// Default vehicle only. The actuator demand is acceleration and steering angle.
using State = Eigen::Matrix<double, 8, 1>;
using Demand = Eigen::Vector2d;
State advance(State x, Demand demand, double mu);
} // namespace bicycle
