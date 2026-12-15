// SPDX-License-Identifier: GPL-3.0-or-later
#ifndef ADAPTIVE_ZOOM_HPP
#define ADAPTIVE_ZOOM_HPP

#include "input/config.hpp"
#include "motion/quaternion.hpp"
#include <optional>

namespace eis {

class AdaptiveZoom {
public:
    explicit AdaptiveZoom(const Config &config);
    double update(const std::vector<Eigen::Matrix3d> &rows, double time_ms);
    double update_with_pose(std::vector<Eigen::Matrix3d> &rows, double time_ms);
    double update_with_pose(std::vector<Eigen::Matrix3d> &rows, double time_ms,
                            const Eigen::Quaterniond &target, const std::vector<Pose> &poses);

private:
    double apply_pose_constraint(std::vector<Eigen::Matrix3d> &rows, double time_ms, const Eigen::Quaterniond *target);

    const Config &config_;
    double widest_fov_ = 1;
    double previous_ms_ = 0, slow_fov_ = 0, fast_fov_ = 0;
    Eigen::Quaterniond target_offset_ = Eigen::Quaterniond::Identity();
    std::optional<Eigen::Quaterniond> last_output_;
    Eigen::Quaterniond last_step_ = Eigen::Quaterniond::Identity();
    double last_interval_ms_ = 0;
};

} // namespace eis

#endif  // ADAPTIVE_ZOOM_HPP
