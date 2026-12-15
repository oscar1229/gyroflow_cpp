// SPDX-License-Identifier: GPL-3.0-or-later
#ifndef FISHEYE_HPP
#define FISHEYE_HPP

#include "input/config.hpp"
#include <opencv2/core.hpp>
#include <optional>

namespace eis {

cv::Point2d lens_project(const Config &config, const Eigen::Vector3d &ray);
std::optional<Eigen::Vector3d> lens_unproject(const Config &config, const cv::Point2d &pixel);

} // namespace eis

#endif  // FISHEYE_HPP
