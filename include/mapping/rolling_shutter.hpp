// SPDX-License-Identifier: GPL-3.0-or-later
#ifndef ROLLING_SHUTTER_HPP
#define ROLLING_SHUTTER_HPP

#include "input/config.hpp"
#include "motion/quaternion.hpp"

namespace eis {

double virtual_height(const Config &config);

Eigen::Quaterniond at_video(const std::vector<Pose> &poses, const Config &config, double time_ms);

} // namespace eis

#endif  // ROLLING_SHUTTER_HPP
