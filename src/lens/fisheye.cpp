// SPDX-License-Identifier: GPL-3.0-or-later
#include "lens/fisheye.hpp"
#include <algorithm>
#include <cmath>

namespace eis {

namespace {

double distorted_angle(const Config &c, double theta) {
    double t2 = theta * theta;
    return theta *
            (1 + t2 * (c.distortion[0] + t2 * (c.distortion[1] + t2 * (c.distortion[2] + t2 * c.distortion[3]))));
}

} // namespace

cv::Point2d lens_project(const Config &c, const Eigen::Vector3d &v) {
    double r = std::hypot(v.x(), v.y()), theta = std::atan2(r, v.z());
    if (theta > c.field_limit)
        return {-99999, -99999};
    if (r < 1e-12)
        return {c.cx, c.cy};

    double td = distorted_angle(c, theta);
    return {c.fx * td * v.x() / r + c.cx, c.fy * td * v.y() / r + c.cy};
}

std::optional<Eigen::Vector3d> lens_unproject(const Config &c, const cv::Point2d &pixel) {
    double x = (pixel.x - c.cx) / c.fx, y = (pixel.y - c.cy) / c.fy;
    double radius = std::hypot(x, y);
    if (radius < 1e-12)
        return Eigen::Vector3d::UnitZ().eval();

    // The calibrated fisheye profile is monotone within its field limit.
    double lo = 0, hi = std::min(c.field_limit, std::acos(-1.0));
    if (!(radius <= distorted_angle(c, hi)))
        return std::nullopt;

    for (int i = 0; i < 24; ++i) {
        double mid = (lo + hi) / 2;
        if (distorted_angle(c, mid) < radius)
            lo = mid;
        else
            hi = mid;
    }

    double theta = (lo + hi) / 2;
    double scale = std::sin(theta) / radius;
    return Eigen::Vector3d{x * scale, y * scale, std::cos(theta)};
}

} // namespace eis
