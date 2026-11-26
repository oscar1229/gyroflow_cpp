// SPDX-License-Identifier: GPL-3.0-or-later
#include "mapping/rolling_shutter.hpp"
#include "synchronization/time_offset.hpp"
#include <cmath>

namespace eis {

namespace {

using Q = Eigen::Quaterniond;

} // namespace

double virtual_height(const Config &c) {
    return 2 * std::floor(c.input_width * double(c.output_height) / c.output_width / 2);
}

Q at_video(const std::vector<Pose> &p, const Config &c, double t) {
    return orientation_at(p, std::round(motion_time(c, t) * 1000) / 1000);
}

} // namespace eis
