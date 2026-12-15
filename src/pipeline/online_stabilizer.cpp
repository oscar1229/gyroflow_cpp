// SPDX-License-Identifier: GPL-3.0-or-later
#include "pipeline/online_stabilizer.hpp"
#include "pipeline/gyroflow_smoothing.hpp"
#include "synchronization/time_offset.hpp"
#include <algorithm>
#include <iostream>

namespace eis {


OnlineStabilizer::OnlineStabilizer(const Config &config) : config_(config), filter_(1 / config.imu_hz) {
}

Eigen::Quaterniond estimate_rotation(VQF &filter, const ImuSample &sample, const Config &config) {
    const auto gyro = (sample.gyro_rad_s - config.gyro_bias_rad_s).eval();
    double gyr[] = {gyro.x(), -gyro.y(), -gyro.z()};
    double acc[] = {sample.accel.x(), -sample.accel.y(), -sample.accel.z()};
    double quat[4];
    filter.update(gyr, acc); // vqf状态更新
    filter.getQuat6D(quat); // 得到估计的四元数

    return Eigen::Quaterniond(quat[0], quat[1], -quat[2], -quat[3]).normalized();
}

void OnlineStabilizer::update(const ImuSample &sample, StageTimes *times) {
    Eigen::Quaterniond q;
    {
        StageTimer timer(times, Stage::Fusion);
        q = estimate_rotation(filter_, sample, config_); // 得到四元数
    }
    poses_.push_back({sample.time_ms, q});
}

Eigen::Quaterniond OnlineStabilizer::prepare_frame(double video_ms, ImuJsonReader &reader, StageTimes *times) {
    const auto start = times ? std::chrono::steady_clock::now() : std::chrono::steady_clock::time_point{};
    const double cutoff = motion_time(config_, video_ms + config_.delay_ms); // 截至时间
    const double earliest = motion_time(config_, video_ms - config_.readout_ms / 2); // 图像首行读取的时间
    const double center = motion_time(config_, video_ms); // 图像中间行读取时间
    const double history_start = motion_time(config_, video_ms - 5.0 * config_.max_smoothness_ms);
    const double keep_from = std::min(earliest, history_start);

    // Keep one predecessor for rolling-shutter interpolation and for the forward filter state.
    auto first = std::lower_bound(poses_.begin(), poses_.end(), keep_from,
                                    [](const Pose &pose, double time) { return pose.time_ms < time; });
    if (first != poses_.begin())
        --first;
    poses_.erase(poses_.begin(), first);

    while (auto sample = reader.read_through(cutoff)) {
        update(*sample, times); // 更新姿态轨迹，保存(时间戳,四元数)
        // A large input seek must not retain every sample between the two frames.
        // 大幅度时间跳跃情况下更新
        if (poses_.size() >= 2 && poses_[poses_.size() - 2].time_ms < keep_from &&
            sample->time_ms < keep_from) {
            poses_.erase(poses_.begin(), poses_.end() - 1);
        }
    }
    // 耗时统计
    if (times) {
        // Attribute VQF separately and keep the remaining read-loop time under IMU input.
        const auto elapsed = std::chrono::steady_clock::now() - start;
        (*times)[Stage::Imu] += std::chrono::duration<double, std::milli>(elapsed).count()
                                - (*times)[Stage::Fusion];
    }
    StageTimer smoothing(times, Stage::Smoothing);
    if (poses_.empty())
        return Eigen::Quaterniond::Identity();

    return orientation_at(smooth_gyroflow_default(config_, poses_), center);
}

} // namespace eis
