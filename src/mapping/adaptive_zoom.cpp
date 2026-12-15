// SPDX-License-Identifier: GPL-3.0-or-later
#include "mapping/adaptive_zoom.hpp"
#include "lens/fisheye.hpp"
#include "mapping/gyroflow_map.hpp"
#include "mapping/rolling_shutter.hpp"
#include "synchronization/time_offset.hpp"
#include <algorithm>
#include <cmath>

namespace eis {
namespace {

// Gyroflow's max_zoom_out_fov, specialized for rectilinear output and an OpenCV fisheye.
double widest_fov(const Config &c) {
    const double corner = std::hypot(std::max(c.cx, c.input_width - c.cx) / c.fx,
                                    std::max(c.cy, c.input_height - c.cy) / c.fy);
    const auto &k = c.distortion;
    const double max_angle = std::min(c.field_limit, std::acos(-1.0) / 2 - 1e-5);
    double best = 0, least_stretch = INFINITY, fallback = 0;
    for (int i = 1; i <= 200; ++i) {
        double angle = max_angle * i / 200, a = angle * angle;
        double radius = angle * (1 + a * (k[0] + a * (k[1] + a * (k[2] + a * k[3]))));
        if (radius > corner)
            break;
        double derivative = 1 + a * (3*k[0] + a * (5*k[1] + a * (7*k[2] + a * 9*k[3])));
        if (derivative <= 0)
            break;
        double stretch = c.output_width / ((c.fx + c.fy) * derivative * std::sin(angle) * std::cos(angle));
        if (stretch <= 4)
            best = angle;
        if (stretch < least_stretch) {
            least_stretch = stretch;
            fallback = angle;
        }
    }
    return 2 * c.fx * std::tan(best > 0 ? best : fallback) / c.input_width;
}

bool fits(const Config &c, const std::vector<Eigen::Matrix3d> &rows, double fov) {
    auto inside = [&](double x, double y) {
        const auto p = source_pixel(c, rows, fov, x, y);
        return p.x >= 0 && p.x < c.input_width && p.y >= 0 && p.y < c.input_height;
    };
    // Include edge midpoints: on a fisheye these can limit coverage before the corners.
    for (int i = 0; i <= 32; ++i) {
        const double x = c.output_width * i / 32.0, y = c.output_height * i / 32.0;
        if (!inside(x, 0) || !inside(x, c.output_height) ||
            !inside(0, y) || !inside(c.output_width, y))
            return false;
    }
    return true;
}

double fit_fov(const Config &c, const std::vector<Eigen::Matrix3d> &rows, double low, double high, int iterations) {
    for (int i = 0; i < iterations; ++i) {
        const double mid = (low + high) / 2;
        if (fits(c, rows, mid))
            low = mid;
        else
            high = mid;
    }
    return low;
}

} // namespace

AdaptiveZoom::AdaptiveZoom(const Config &config) : config_(config) {
    if (config.adaptive_zoom_window_ms > 0)
        widest_fov_ = widest_fov(config);
}

double AdaptiveZoom::update(const std::vector<Eigen::Matrix3d> &rows, double time_ms) {
    const auto &c = config_;
    const double floor = 1 / c.zoom;
    if (c.adaptive_zoom_window_ms == 0)
        return floor;

    const double coverage = fit_fov(c, rows, floor, std::max(floor, widest_fov_), 15);
    // Three source-width-scaled pixels per side, as in Gyroflow's zooming pass.
    const double margin = 6 / std::min(double(c.input_width), virtual_height(c));
    const double measured = std::max(floor, coverage - margin);
    if (slow_fov_ == 0) {
        slow_fov_ = fast_fov_ = measured;
    } else {
        const double dt = std::max(0.0, time_ms - previous_ms_);
        auto follow = [dt](double previous, double value, double tau_ms) {
            return std::min(value, value + (previous - value) * std::exp(-dt / tau_ms));
        };
        slow_fov_ = follow(slow_fov_, measured, c.adaptive_zoom_window_ms);
        fast_fov_ = follow(fast_fov_, slow_fov_, 200);
    }
    previous_ms_ = time_ms;
    return fast_fov_;
}

double AdaptiveZoom::update_with_pose(std::vector<Eigen::Matrix3d> &rows, double time_ms) {
    last_output_.reset();
    last_interval_ms_ = 0;
    return apply_pose_constraint(rows, time_ms, nullptr);
}

double AdaptiveZoom::update_with_pose(std::vector<Eigen::Matrix3d> &rows, double time_ms,
                                        const Eigen::Quaterniond &target, const std::vector<Pose> &poses) {
    if (config_.pose_response_ms == 0 || config_.zoom_step_percent == 0 || config_.adaptive_zoom_window_ms == 0 ||
        poses.empty())
        return update_with_pose(rows, time_ms);

    const double dt = time_ms - previous_ms_;
    const double previous_fov = fast_fov_;
    double fov = apply_pose_constraint(rows, time_ms, &target);
    if (last_interval_ms_ <= 0 || previous_fov <= 0 || config_.delay_ms == 0)
        return fov;

    // Reserve room for motion already visible within this frame's IMU lookahead.
    const double step = std::pow(1 + config_.zoom_step_percent / 100, dt * 30 / 1000);
    const double floor = std::max(1 / config_.zoom, previous_fov / step);
    const double horizon = std::min(config_.delay_ms, 3 * dt);
    const double start = motion_time(config_, time_ms);
    const double cutoff = motion_time(config_, time_ms + config_.delay_ms);
    const auto end_pose = std::upper_bound(poses.begin(), poses.end(), cutoff,
        [](double t, const Pose &pose) { return t < pose.time_ms; });
    if (end_pose == poses.begin())
        return fov;

    for (double lead : {horizon / 2, horizon}) {
        const double end = motion_time(config_, time_ms + lead);
        const double covered = std::min(end, (end_pose - 1)->time_ms);
        if (covered <= start || covered < poses.front().time_ms)
            continue;
        const double steps = (lead / dt) * (covered - start) / (end - start);
        const auto predicted = *last_output_ * slerp(Eigen::Quaterniond::Identity(), last_step_, steps);
        const std::vector<Eigen::Matrix3d> preview{
            (orientation_at(poses, covered).conjugate() * predicted).toRotationMatrix()};
        const double allowance = std::pow(step, steps);
        if (fov <= floor || fits(config_, preview, fov / allowance))
            continue;
        fov = allowance * fit_fov(config_, preview, floor / allowance, fov / allowance, 8);
    }
    fast_fov_ = fov;
    return fov;
}

double AdaptiveZoom::apply_pose_constraint(std::vector<Eigen::Matrix3d> &rows, double time_ms,
                                            const Eigen::Quaterniond *target) {
    const double dt = time_ms - previous_ms_;
    if (fast_fov_ == 0 || config_.zoom_step_percent == 0 || config_.adaptive_zoom_window_ms == 0 || dt <= 0) {
        if (target)
            last_output_ = *target;
        last_interval_ms_ = 0;
        target_offset_.setIdentity();
        return update(rows, time_ms);
    }

    const double step = std::pow(1 + config_.zoom_step_percent / 100, dt * 30 / 1000);
    const double wanted = std::max(1 / config_.zoom, fast_fov_ / step);
    const double margin = 6 / std::min(double(config_.input_width), virtual_height(config_));
    const auto identity = Eigen::Quaterniond::Identity();
    auto offset = target_offset_.slerp(-std::expm1(-dt / 200), identity);

    // Predict in world coordinates from the last two rendered targets, including their crop corrections.
    if (target && last_output_ && last_interval_ms_ > 0 && dt <= 2 * last_interval_ms_) {
        const double retain = std::exp(-dt / config_.pose_response_ms);
        const auto predicted = *last_output_ * slerp(identity, last_step_, dt / last_interval_ms_);
        offset = offset.slerp(retain, target->conjugate() * predicted).normalized();
    }

    if (!target && offset.angularDistance(identity) < 1e-7 && fits(config_, rows, wanted + margin)) {
        target_offset_ = identity;
        return update(rows, time_ms);
    }

    const auto center = Eigen::Quaterniond(rows[rows.size() / 2].transpose());
    std::vector<Eigen::Matrix3d> adjusted(rows.size());
    auto apply = [&](const Eigen::Quaterniond &rotation) {
        const Eigen::Matrix3d matrix = rotation.toRotationMatrix();
        for (size_t i = 0; i < rows.size(); ++i)
            adjusted[i].noalias() = rows[i] * matrix;
    };

    apply(offset);
    if (!fits(config_, adjusted, wanted + margin)) {
        double low = 0, high = 1;
        for (int i = 0; i < 10; ++i) {
            const double mid = (low + high) / 2;
            apply(offset.slerp(mid, center));
            if (fits(config_, adjusted, wanted + margin))
                high = mid;
            else
                low = mid;
        }
        offset = offset.slerp(high, center);
        apply(offset);
    }

    target_offset_ = offset;
    if (target) {
        const Eigen::Quaterniond output = (*target * offset).normalized();
        last_interval_ms_ = last_output_ ? dt : 0;
        if (last_output_)
            last_step_ = (last_output_->conjugate() * output).normalized();
        last_output_ = output;
    }

    rows.swap(adjusted);
    return update(rows, time_ms);
}

} // namespace eis
