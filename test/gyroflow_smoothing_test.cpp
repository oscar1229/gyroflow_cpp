// SPDX-License-Identifier: GPL-3.0-or-later
#include "pipeline/gyroflow_smoothing.hpp"
#include <cmath>
#include <iostream>
#include <stdexcept>

namespace {

constexpr double pi = 3.14159265358979323846;

void check(bool condition, const char *message) {
    if (!condition)
        throw std::runtime_error(message);
}

eis::Pose yaw(double time_ms, double degrees) {
    return {time_ms, Eigen::Quaterniond(Eigen::AngleAxisd(degrees * pi / 180.0,
                                                            Eigen::Vector3d::UnitY()))};
}

eis::Config config() {
    eis::Config c{};
    c.input_width = 2704;
    c.input_height = 2028;
    c.fx = 1186.5406922791753;
    c.fy = 1186.4700338586501;
    c.cx = 1352;
    c.cy = 1014;
    c.distortion = {0.04440465777694087, 0.01946789951179939, -0.004476697539343917,
                    -0.002042912877740792};
    c.field_limit = 1.7237521127830473;
    return c;
}

void stationary_pose_stays_stationary() {
    std::vector<eis::Pose> poses;
    for (int i = 0; i <= 200; ++i)
        poses.push_back(yaw(i * 5.0, 30));

    const auto result = eis::smooth_gyroflow_default(config(), poses);
    check(result.size() == poses.size(), "Smoothing changed the pose count");
    for (const auto &pose : result)
        check(pose.rotation.angularDistance(poses.front().rotation) < 1e-10,
                "A stationary orientation drifted during smoothing");
}

void irregular_timestamps_remain_finite_and_ordered() {
    const std::vector<double> times{0, 2.5, 7.5, 7.5, 15, 24, 36, 51, 70, 94, 125};
    std::vector<eis::Pose> poses;
    for (double time : times)
        poses.push_back(yaw(time, 0.4 * time));

    const auto result = eis::smooth_gyroflow_default(config(), poses);
    check(result.size() == poses.size(), "Irregular input changed the pose count");
    for (size_t i = 0; i < result.size(); ++i) {
        check(result[i].time_ms == times[i], "Smoothing changed an input timestamp");
        check(result[i].rotation.coeffs().allFinite(), "Irregular timestamps produced a non-finite pose");
        check(std::abs(result[i].rotation.norm() - 1.0) < 1e-10, "A smoothed pose is not normalized");
    }
}

void second_pass_changes_a_localized_turn() {
    auto c = config();
    std::vector<eis::Pose> poses;
    for (int i = 0; i <= 200; ++i) {
        double angle = i < 100 ? 0.0 : (i == 100 ? 12.0 : 0.0);
        poses.push_back(yaw(i * 5.0, angle));
    }

    c.second_pass = false;
    const auto first_pass = eis::smooth_gyroflow_default(c, poses);
    c.second_pass = true;
    const auto second_pass = eis::smooth_gyroflow_default(c, poses);
    double difference = 0;
    for (size_t i = 0; i < poses.size(); ++i)
        difference += first_pass[i].rotation.angularDistance(second_pass[i].rotation);
    check(difference > 1e-5, "The configured second smoothing pass had no effect");
}

void high_speed_motion_gets_faster_response() {
    auto make_turn = [](double step_degrees, int count) {
        std::vector<eis::Pose> poses;
        double angle = 0;
        for (int i = 0; i < 240; ++i) {
            if (i >= 80 && i < 80 + count)
                angle += step_degrees;
            poses.push_back(yaw(i * 5.0, angle));
        }
        return poses;
    };
    const auto slow_turn = make_turn(0.1, 100);
    const auto fast_turn = make_turn(10.0, 1);
    auto response_config = config();
    response_config.second_pass = false;
    const auto slow_smoothed = eis::smooth_gyroflow_default(response_config, slow_turn);
    const auto fast_smoothed = eis::smooth_gyroflow_default(response_config, fast_turn);

    const size_t slow_after_turn = 200;
    const size_t fast_after_turn = 100;
    const double slow_error =
        slow_smoothed[slow_after_turn].rotation.angularDistance(slow_turn[slow_after_turn].rotation);
    const double fast_error =
        fast_smoothed[fast_after_turn].rotation.angularDistance(fast_turn[fast_after_turn].rotation);
    if (!(fast_error < slow_error))
        throw std::runtime_error("Adaptive response errors, fast=" + std::to_string(fast_error) +
                                ", slow=" + std::to_string(slow_error));
}

void direction_window_reduces_sway_and_preserves_pan() {
    std::vector<eis::Pose> pan, sway;
    for (int i = 0; i < 800; ++i) {
        double t = i * 5.0;
        pan.push_back(yaw(t, 0.02 * t));
        sway.push_back(yaw(t, 6 * std::sin(2 * pi * t / 500)));
    }

    auto c = config();
    const auto original_pan = eis::smooth_gyroflow_default(c, pan);
    const auto original_sway = eis::smooth_gyroflow_default(c, sway);
    c.direction_window_ms = 500;
    const auto filtered_pan = eis::smooth_gyroflow_default(c, pan);
    const auto filtered_sway = eis::smooth_gyroflow_default(c, sway);

    double old_energy = 0, new_energy = 0;
    for (size_t i = 200; i < 600; ++i) {
        check(original_pan[i].rotation.angularDistance(filtered_pan[i].rotation) < 1e-8,
                "Direction window attenuated a constant-rate pan");
        old_energy += std::pow(original_sway[i].rotation.angularDistance(Eigen::Quaterniond::Identity()), 2);
        new_energy += std::pow(filtered_sway[i].rotation.angularDistance(Eigen::Quaterniond::Identity()), 2);
    }
    check(new_energy < old_energy, "Direction window did not reduce oscillation energy");
}

} // namespace

int main() {
    try {
        stationary_pose_stays_stationary();
        irregular_timestamps_remain_finite_and_ordered();
        second_pass_changes_a_localized_turn();
        high_speed_motion_gets_faster_response();
        direction_window_reduces_sway_and_preserves_pan();
        std::cout << "Gyroflow Default smoothing behavior passed\n";
        return 0;
    } catch (const std::exception &error) {
        std::cerr << error.what() << '\n';
        return 1;
    }
}
