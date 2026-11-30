// SPDX-License-Identifier: GPL-3.0-or-later
#pragma once

#include "input/config.hpp"
#include "motion/quaternion.hpp"
#include <vector>

namespace eis {

std::vector<Pose> smooth_gyroflow_default(const Config &config, const std::vector<Pose> &poses);

} // namespace eis
