// SPDX-License-Identifier: GPL-3.0-or-later
#pragma once

#include "input/config.hpp"
#include "motion/quaternion.hpp"
#include <opencv2/core.hpp>

namespace eis {

void make_gyroflow_map(const Config &config, const std::vector<Pose> &poses, double video_ms,
                       const Eigen::Quaterniond &target, cv::Mat &x, cv::Mat &y);

} // namespace eis
