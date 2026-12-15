// SPDX-License-Identifier: GPL-3.0-or-later
#ifndef GYROFLOW_SMOOTHING_HPP
#define GYROFLOW_SMOOTHING_HPP

#include "input/config.hpp"
#include "motion/quaternion.hpp"
#include <vector>

namespace eis {

std::vector<Pose> smooth_gyroflow_default(const Config &config, const std::vector<Pose> &poses);

} // namespace eis

#endif  // GYROFLOW_SMOOTHING_HPP
