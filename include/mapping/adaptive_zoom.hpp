// SPDX-License-Identifier: GPL-3.0-or-later
#pragma once

#include "input/config.hpp"

namespace eis {

class AdaptiveZoom {
public:
    explicit AdaptiveZoom(const Config &config);
    double update(const std::vector<Eigen::Matrix3d> &rows, double time_ms);

private:
    const Config &config_;
    double widest_fov_ = 1;
    double previous_ms_ = 0, slow_fov_ = 0, fast_fov_ = 0;
};

} // namespace eis
