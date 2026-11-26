// SPDX-License-Identifier: GPL-3.0-or-later
#pragma once

#include "input/config.hpp"
#include "motion/quaternion.hpp"

namespace eis {

double virtual_height(const Config &config);

Eigen::Quaterniond at_video(const std::vector<Pose> &poses, const Config &config, double time_ms);

} // namespace eis
