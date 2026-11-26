// SPDX-License-Identifier: GPL-3.0-or-later
#pragma once

#include "input/config.hpp"
#include "input/imu_json.hpp"
#include "motion/quaternion.hpp"
#include "pipeline/timing.hpp"
#include "vqf.hpp"

namespace eis {

class OnlineStabilizer {
public:
    explicit OnlineStabilizer(const Config &config);

    // Call in presentation order using the same reader and increasing frame timestamps.
    Eigen::Quaterniond prepare_frame(double video_ms, ImuJsonReader &reader, StageTimes *times = nullptr);

    const std::vector<Pose> &poses() const {
        return poses_;
    }

private:
    void update(const ImuSample &sample, StageTimes *times);

    const Config &config_;
    VQF filter_;
    std::vector<Pose> poses_, smoothed_;
};

} // namespace eis
