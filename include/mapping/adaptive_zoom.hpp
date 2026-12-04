// SPDX-License-Identifier: GPL-3.0-or-later
#pragma once

#include "input/config.hpp"
#include <Eigen/Geometry>

namespace eis {

class AdaptiveZoom {
public:
    explicit AdaptiveZoom(const Config &config);
    double update(const std::vector<Eigen::Matrix3d> &rows, double time_ms);
    double update_with_pose(std::vector<Eigen::Matrix3d> &rows, double time_ms);

private:
    const Config &config_;
    double widest_fov_ = 1;
    double previous_ms_ = 0, slow_fov_ = 0, fast_fov_ = 0;
    Eigen::Quaterniond target_offset_ = Eigen::Quaterniond::Identity();
};

} // namespace eis
