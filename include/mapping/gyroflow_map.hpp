// SPDX-License-Identifier: GPL-3.0-or-later
#ifndef GYROFLOW_MAP_HPP
#define GYROFLOW_MAP_HPP

#include "input/config.hpp"
#include "motion/quaternion.hpp"
#include <opencv2/core.hpp>

namespace eis {

cv::Point2d source_pixel(const Config &config, const std::vector<Eigen::Matrix3d> &rows,
                        double fov, double x, double y);

std::vector<Eigen::Matrix3d> rolling_shutter_matrices(const Config &config, const std::vector<Pose> &poses,
                                                        double video_ms, const Eigen::Quaterniond &target);

void make_gyroflow_map(const Config &config, const std::vector<Pose> &poses, double video_ms,
                        const Eigen::Quaterniond &target, cv::Mat &x, cv::Mat &y);

void make_gyroflow_map(const Config &config, const std::vector<Eigen::Matrix3d> &rows, cv::Mat &x, cv::Mat &y);

void make_gyroflow_map(const Config &config, const std::vector<Eigen::Matrix3d> &rows, double fov,
                        cv::Mat &x, cv::Mat &y);

} // namespace eis

#endif  // GYROFLOW_MAP_HPP
