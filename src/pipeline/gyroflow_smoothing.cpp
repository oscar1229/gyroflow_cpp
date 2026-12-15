// SPDX-License-Identifier: GPL-3.0-or-later
#include "pipeline/gyroflow_smoothing.hpp"
#include <algorithm>
#include <cmath>
#include <utility>

namespace eis {
namespace {

constexpr double pi = 3.14159265358979323846;
constexpr double degrees_per_radian = 180.0 / pi;
using Q = Eigen::Quaterniond;
using V3 = Eigen::Vector3d;
using Factors = std::vector<V3>;

double weight(double dt_ms, double tau_ms) {
    return -std::expm1(-dt_ms / tau_ms);
}

Q toward(const Q &from, const Q &to, double amount) {
    return slerp(from, to, std::clamp(amount, 0.0, 1.0));
}

Q shortest_delta(const Q &from, const Q &to) {
    Q delta = (from.conjugate() * to).normalized();
    if (delta.w() < 0)
        delta.coeffs() *= -1;
    return delta;
}

V3 delta_angles(const Q &delta) {
    return delta.toRotationMatrix().eulerAngles(0, 1, 2).cwiseAbs();
}

double diagonal_fov_ratio(const Config &config) {
    const double diagonal_pixels = std::hypot(config.input_width, config.input_height);
    return 2 * std::atan(diagonal_pixels / (2 * config.fy)) * degrees_per_radian / 120.0;
}

std::vector<Q> one_direction(const std::vector<Q> &input, const Factors &factors, bool per_axis) {
    std::vector<Q> output;
    output.reserve(input.size());
    Q current = input.front();
    output.push_back(current);
    for (size_t i = 1; i < input.size(); ++i) {
        if (per_axis) {
            const V3 signed_euler = (current.conjugate() * input[i]).toRotationMatrix().eulerAngles(0, 1, 2);
            const V3 step = signed_euler.cwiseProduct(factors[i].cwiseMin(V3::Ones()));
            const Q adjustment = Eigen::AngleAxisd(step[0], V3::UnitX()) *
                                Eigen::AngleAxisd(step[1], V3::UnitY()) *
                                Eigen::AngleAxisd(step[2], V3::UnitZ());
            current = (current * adjustment).normalized();
        } else {
            current = toward(current, input[i], factors[i][0]);
        }
        output.push_back(current);
    }

    return output;
}

std::vector<Q> two_directions(const std::vector<Q> &input, const Factors &factors, bool per_axis) {
    std::vector<Q> forward = one_direction(input, factors, per_axis);
    std::reverse(forward.begin(), forward.end());
    Factors reverse_factors = factors;
    std::reverse(reverse_factors.begin(), reverse_factors.end());
    forward = one_direction(forward, reverse_factors, per_axis);
    std::reverse(forward.begin(), forward.end());
    return forward;
}

void smooth_values(Factors &values, const std::vector<double> &times, double tau_ms) {
    for (size_t i = 1; i < values.size(); ++i) {
        const double alpha = weight(times[i] - times[i - 1], tau_ms);
        values[i] = values[i - 1] * (1 - alpha) + values[i] * alpha;
    }
    // Match Gyroflow Default's reverse-pass seed at the first sample.
    V3 previous_value = values.front();
    for (size_t i = values.size(); i-- > 1;) {
        const size_t index = i - 1;
        const double alpha = weight(times[index + 1] - times[index], tau_ms);
        values[index] = previous_value * (1 - alpha) + values[index] * alpha;
        previous_value = values[index];
    }
}

struct AdaptiveSmoothing {
    Factors velocity_ratio;
    Factors factors;
};

// Angular speed alone treats a rapid reversal as a pan. Compare the net
// rotation to the angular distance travelled within the available samples.
void attenuate_reversals(const std::vector<Pose> &poses, double window_ms, Factors &velocities) {
    std::vector<double> arc(poses.size(), 0.0);
    for (size_t i = 1; i < poses.size(); ++i)
        arc[i] = arc[i - 1] + poses[i - 1].rotation.angularDistance(poses[i].rotation);

    size_t left = 0, right = 0;
    for (size_t i = 0; i < poses.size(); ++i) {
        const double t = poses[i].time_ms;
        while (left + 1 < i && poses[left + 1].time_ms <= t - window_ms / 2)
            ++left;
        while (right + 1 < poses.size() && poses[right + 1].time_ms <= t + window_ms / 2)
            ++right;

        const double travelled = arc[right] - arc[left];
        if (travelled <= 1e-8)
            continue;
        const double net = poses[left].rotation.angularDistance(poses[right].rotation);
        const double consistency = std::clamp(net / travelled, 0.0, 1.0);
        velocities[i] *= 0.5 + 0.5 * consistency;
    }
}

AdaptiveSmoothing adaptive_factors(const std::vector<Pose> &poses, const Config &config,
                                    bool lower_velocity_limit) {
    const size_t count = poses.size();
    Factors velocities(count, V3::Zero());
    std::vector<double> times(count);
    for (size_t i = 0; i < count; ++i)
        times[i] = poses[i].time_ms;

    for (size_t i = 1; i < count; ++i) {
        const double dt = times[i] - times[i - 1];
        if (!(dt > 0) || !std::isfinite(dt))
            continue;
        const Q delta = shortest_delta(poses[i - 1].rotation, poses[i].rotation);
        if (config.per_axis)
            velocities[i] = delta_angles(delta) * (degrees_per_radian * 1000.0 / dt);
        else {
            const double angle = 2 * std::atan2(delta.vec().norm(), std::max(0.0, delta.w()));
            velocities[i].setConstant(angle * degrees_per_radian * 1000.0 / dt);
        }
    }
    smooth_values(velocities, times, config.alpha_0_1s_ms);
    if (config.direction_window_ms > 0)
        attenuate_reversals(poses, config.direction_window_ms, velocities);

    Factors ratios(count, V3::Zero());
    const double fov_ratio = diagonal_fov_ratio(config);
    const double pass_scale = lower_velocity_limit ? 0.5 : 1.0;
    for (size_t i = 0; i < count; ++i) {
        const V3 limits = config.per_axis
                                ? V3(config.smoothness_pitch, config.smoothness_yaw, config.smoothness_roll)
                                : V3::Constant(config.smoothness);
        const V3 max_velocity = (500.0 * fov_ratio * pass_scale) * limits;
        for (int axis = 0; axis < 3; ++axis)
            ratios[i][axis] = velocities[i][axis] / max_velocity[axis];
        if (!config.per_axis)
            ratios[i].setConstant(ratios[i][0]);
    }

    Factors factors(count, V3::Ones());
    const double first_dt = times[1] - times[0];
    const double first_slow = weight(first_dt, config.max_smoothness_ms);
    const double first_fast = weight(first_dt, config.alpha_0_1s_ms);
    for (int axis = 0; axis < 3; ++axis)
        factors[0][axis] =
            std::min(1.0, first_slow * (1.0 - ratios[0][axis]) + first_fast * ratios[0][axis]);
    for (size_t i = 1; i < count; ++i) {
        const double dt = times[i] - times[i - 1];
        const double slow = weight(dt, config.max_smoothness_ms);
        const double fast = weight(dt, config.alpha_0_1s_ms);
        for (int axis = 0; axis < 3; ++axis)
            factors[i][axis] = std::min(1.0, slow * (1.0 - ratios[i][axis]) + fast * ratios[i][axis]);
    }
    return {std::move(ratios), std::move(factors)};
}

Factors movement_distance(const std::vector<Pose> &raw, const std::vector<Q> &smoothed, bool per_axis) {
    Factors distances(raw.size(), V3::Zero());
    V3 maximum = V3::Zero();
    for (size_t i = 0; i < raw.size(); ++i) {
        const Q delta = shortest_delta(raw[i].rotation, smoothed[i]);
        if (per_axis)
            distances[i] = delta_angles(delta);
        else
            distances[i].setConstant(2 * std::atan2(delta.vec().norm(), std::max(0.0, delta.w())));
        maximum = maximum.cwiseMax(distances[i]);
    }

    for (auto &distance : distances)
        for (int axis = 0; axis < 3; ++axis) {
            if (maximum[axis] <= 1e-12) {
                distance[axis] = 0;
                continue;
            }
            distance[axis] /= maximum[axis];
            if (distance[axis] < 0.5)
                distance[axis] = 0;
        }
    return distances;
}

void normalize_distance(Factors &distances) {
    V3 maximum = V3::Zero();
    for (const auto &distance : distances)
        maximum = maximum.cwiseMax(distance);
    for (auto &distance : distances)
        for (int axis = 0; axis < 3; ++axis)
            distance[axis] = maximum[axis] <= 1e-12 ? 0 : (distance[axis] / maximum[axis] + 1) / 2;
}

} // namespace

std::vector<Pose> smooth_gyroflow_default(const Config &config, const std::vector<Pose> &poses) {
    if (poses.size() < 2)
        return poses;

    const auto adaptive = adaptive_factors(poses, config, config.second_pass); // 估算角速度并平滑
    const Factors &velocity_ratio = adaptive.velocity_ratio;
    const Factors &first_factors = adaptive.factors; // 根据时间戳远近配置权重
    std::vector<Q> raw; // 归一化后的原始四元数
    raw.reserve(poses.size());
    for (const auto &pose : poses)
        raw.push_back(pose.rotation.normalized());

    std::vector<Q> first_pass = two_directions(raw, first_factors, config.per_axis); // 双向滤波

    // 第二轮平滑
    if (config.second_pass) {
        Factors distances = movement_distance(poses, first_pass, config.per_axis); // 计算第一轮朝向转动了多少
        std::vector<double> times; // 时间戳
        times.reserve(poses.size());
        for (const auto &pose : poses)
            times.push_back(pose.time_ms);
        smooth_values(distances, times, config.alpha_0_1s_ms); // 双向低通滤波
        normalize_distance(distances);

        Factors second_factors = first_factors;
        for (size_t i = 0; i < poses.size(); ++i) // 遍历每个姿态、每个分量
            for (int axis = 0; axis < 3; ++axis) {
                const double dt = i == 0 ? poses[1].time_ms - poses[0].time_ms
                                            : poses[i].time_ms - poses[i - 1].time_ms;
                const double slow = weight(dt, config.max_smoothness_ms); // 慢跟随权重
                const double fast = weight(dt, config.alpha_0_1s_ms); // 快跟随权重
                const double amount = velocity_ratio[i][axis] * distances[i][axis];
                second_factors[i][axis] = std::min(1.0, slow * (1 - amount) + fast * amount);
            }
        std::vector<Q> second = two_directions(first_pass, second_factors, config.per_axis);
        for (size_t i = 0; i < poses.size(); ++i)
            first_pass[i] = second[i];
    }

    std::vector<Pose> result = poses;
    for (size_t i = 0; i < result.size(); ++i)
        result[i].rotation = first_pass[i].normalized();
    return result;
}

} // namespace eis
