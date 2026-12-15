// SPDX-License-Identifier: GPL-3.0-or-later
#include "motion/quaternion.hpp"
#include <algorithm>
#include <cmath>
#include <stdexcept>

namespace eis {

namespace {

using Q = Eigen::Quaterniond;
using V = Eigen::Vector3d;

} // namespace

Q slerp(const Q &a, const Q &b, double t) {
    Q d = a.conjugate() * b;
    if (d.w() < 0)
        d.coeffs() *= -1;
    double s = d.vec().norm();
    if (s == 0)
        return a;

    double half = std::atan2(s, d.w()) * t;
    V v = d.vec() * (std::sin(half) / s);
    return (a * Q(std::cos(half), v.x(), v.y(), v.z())).normalized();
}

Eigen::Quaterniond orientation_at(const std::vector<Pose> &poses, double time_ms) {
    if (poses.empty())
        throw std::runtime_error("Empty pose track");

    auto hi = std::lower_bound(poses.begin(), poses.end(), time_ms,
                                [](const Pose &p, double t) { return p.time_ms < t; });
    if (hi == poses.begin())
        return hi->rotation;
    if (hi == poses.end())
        return poses.back().rotation;

    auto lo = hi - 1;
    return lo->rotation.slerp((time_ms - lo->time_ms) / (hi->time_ms - lo->time_ms), hi->rotation)
        .normalized();
}

} // namespace eis
