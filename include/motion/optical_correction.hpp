// SPDX-License-Identifier: GPL-3.0-or-later
#ifndef OPTICAL_CORRECTION_HPP
#define OPTICAL_CORRECTION_HPP

#include "input/config.hpp"
#include <Eigen/Geometry>
#include <opencv2/core.hpp>
#include <optional>

namespace eis {

class OpticalCorrection {
public:
    explicit OpticalCorrection(const Config &config) : config_(config) {
    }

    // Poses map camera rays into the world. An empty pose breaks the frame pair.
    std::optional<Eigen::Quaterniond> update(const cv::Mat &luma,
                                            const std::optional<Eigen::Quaterniond> &imu_pose,
                                            const Eigen::Quaterniond &target);

private:
    const Config &config_;
    cv::Mat previous_luma_, current_luma_;
    std::optional<Eigen::Quaterniond> previous_pose_;
};

} // namespace eis

#endif  // OPTICAL_CORRECTION_HPP
