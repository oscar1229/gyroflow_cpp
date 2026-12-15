// SPDX-License-Identifier: GPL-3.0-or-later
#ifndef QUATERNION_HPP
#define QUATERNION_HPP

#include <Eigen/Geometry>
#include <vector>

namespace eis {

struct Pose {
    double time_ms;
    Eigen::Quaterniond rotation; // Camera to an arbitrary fixed world frame.
};

Eigen::Quaterniond slerp(const Eigen::Quaterniond &from, const Eigen::Quaterniond &to, double t);

Eigen::Quaterniond orientation_at(const std::vector<Pose> &poses, double time_ms);

} // namespace eis

#endif  // QUATERNION_HPP
