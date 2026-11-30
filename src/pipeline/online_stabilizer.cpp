// SPDX-License-Identifier: GPL-3.0-or-later
#include "pipeline/online_stabilizer.hpp"
#include "pipeline/gyroflow_smoothing.hpp"
#include "synchronization/time_offset.hpp"
#include <algorithm>
#include <cmath>

namespace eis {

namespace {

double weight(double dt_ms, double tau_seconds) {
    return -std::expm1(-dt_ms / (1000 * tau_seconds));
}

} // namespace

OnlineStabilizer::OnlineStabilizer(const Config &config) : config_(config), filter_(1 / config.imu_hz) {
}

Eigen::Quaterniond estimate_rotation(VQF &filter, const ImuSample &sample, const Config &config) {
    const auto gyro = (sample.gyro_rad_s - config.gyro_bias_rad_s).eval();
    double gyr[] = {gyro.x(), -gyro.y(), -gyro.z()};
    double acc[] = {sample.accel.x(), -sample.accel.y(), -sample.accel.z()};
    double quat[4];
    filter.update(gyr, acc);
    filter.getQuat6D(quat);

    return Eigen::Quaterniond(quat[0], quat[1], -quat[2], -quat[3]).normalized();
}

void OnlineStabilizer::update(const ImuSample &sample, StageTimes *times) {
    Eigen::Quaterniond q;
    {
        StageTimer timer(times, Stage::Fusion);
        q = estimate_rotation(filter_, sample, config_);
    }
    StageTimer timer(times, Stage::Smoothing);
    auto smooth = q;
    if (!config_.gyroflow_smoothing && !smoothed_.empty() && config_.smoothing_seconds > 0) {
        const auto &prev = smoothed_.back();
        smooth = slerp(prev.rotation, q, weight(sample.time_ms - prev.time_ms, config_.smoothing_seconds));
    }
    poses_.push_back({sample.time_ms, q});
    smoothed_.push_back({sample.time_ms, smooth});
}

Eigen::Quaterniond OnlineStabilizer::prepare_frame(double video_ms, ImuJsonReader &reader, StageTimes *times) {
    const auto start = times ? std::chrono::steady_clock::now() : std::chrono::steady_clock::time_point{};
    const double cutoff = motion_time(config_, video_ms + config_.delay_ms); // 截至时间
    const double earliest = motion_time(config_, video_ms - config_.readout_ms / 2); // 图像首行读取的时间
    const double center = motion_time(config_, video_ms); // 图像中间行读取时间
    const double history_start = config_.gyroflow_smoothing
                                    ? motion_time(config_, video_ms - 5000.0 * config_.max_smoothness)
                                    : earliest;
    const double keep_from = std::min(earliest, history_start);

    // Keep one predecessor for rolling-shutter interpolation and for the forward filter state.
    auto first = std::lower_bound(poses_.begin(), poses_.end(), keep_from,
                                  [](const Pose &pose, double time) { return pose.time_ms < time; });
    if (first != poses_.begin())
        --first;
    auto discard = first - poses_.begin(); // 丢弃数量
    poses_.erase(poses_.begin(), first);
    smoothed_.erase(smoothed_.begin(), smoothed_.begin() + discard);

    while (auto sample = reader.read_through(cutoff)) {
        update(*sample, times); // 更新姿态轨迹
        // A large input seek must not retain every sample between the two frames.
        // 大幅度时间跳跃情况下更新
        if (poses_.size() >= 2 && poses_[poses_.size() - 2].time_ms < keep_from &&
            sample->time_ms < keep_from) {
            poses_.erase(poses_.begin(), poses_.end() - 1);
            smoothed_.erase(smoothed_.begin(), smoothed_.end() - 1);
        }
    }
    if (times) {
        // VQF and forward smoothing run inside the read loop. Attribute only the remainder to input.
        const auto elapsed = std::chrono::steady_clock::now() - start;
        (*times)[Stage::Imu] += std::chrono::duration<double, std::milli>(elapsed).count()
                                - (*times)[Stage::Fusion] - (*times)[Stage::Smoothing];
    }
    StageTimer smoothing(times, Stage::Smoothing);
    if (poses_.empty())
        return Eigen::Quaterniond::Identity();

    if (config_.gyroflow_smoothing)
        return orientation_at(smooth_gyroflow_default(config_, poses_), center);

    if (config_.smoothing_seconds == 0)
        return orientation_at(poses_, center);

    auto target = orientation_at(smoothed_, center); // 平滑插值目标位姿
    if (center >= smoothed_.back().time_ms) // 无未来样本，则直接使用target
        return target;

    // Run the backward filter only over the future samples admitted for this frame.
    auto next = smoothed_.back();
    for (size_t i = smoothed_.size() - 1; i > 0 && smoothed_[i - 1].time_ms > center; --i) {
        const auto &p = smoothed_[i - 1];
        double alpha = weight(next.time_ms - p.time_ms, config_.smoothing_seconds);
        next.rotation = slerp(next.rotation, p.rotation, alpha);
        next.time_ms = p.time_ms;
    }
    return slerp(next.rotation, target, weight(next.time_ms - center, config_.smoothing_seconds));
}

} // namespace eis
