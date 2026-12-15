// SPDX-License-Identifier: GPL-3.0-or-later
#include "input/imu_json.hpp"
#include "pipeline/online_stabilizer.hpp"
#include "pipeline/gyroflow_smoothing.hpp"
#include <fstream>
#include <iostream>
#include <stdexcept>

namespace {

void check(bool ok, const char *message) {
    if (!ok)
        throw std::runtime_error(message);
}

} // namespace

int main(int argc, char **argv) {
    if (argc != 2)
        return 2;

    const std::filesystem::path path = argv[1];
    try {
        eis::Config config{};
        config.imu_hz = 200;
        config.delay_ms = 10;
        config.readout_ms = 10;
        config.offsets = {{0, 10}};
        config.gyro_bias_rad_s.setZero();
        config.input_width = 2704;
        config.input_height = 2028;
        config.fx = config.fy = 1186.54;
        config.cx = 1352;
        config.cy = 1014;
        config.field_limit = 1.72;

        auto target = [&](double center, double future, const char *suffix, double delay, double video_ms) {
            std::ofstream(path) << "[[0,0,0,0,0,0,-9.81],[5,0,0," << center
                                << ",0,0,-9.81],[10,0,0," << future << ",0,0,-9.81]," << suffix;
            config.delay_ms = delay;
            eis::ImuJsonReader reader(path);
            eis::OnlineStabilizer online(config);
            auto q = online.prepare_frame(video_ms, reader);
            check(online.poses().back().time_ms <= video_ms - 10 + delay + 1e-9,
                    "The online estimator read IMU past the lookahead cutoff");
            return q;
        };

        auto baseline = target(0, 0, "[15,0,0,0,0,0,9.81]]", 10, 10);
        auto different_suffix = target(0, 0, "[15,0,0,40,0,0,9.81]]", 10, 10);
        auto unread_suffix = target(0, 0, "[15,invalid", 10, 10);
        check(baseline.angularDistance(different_suffix) == 0 &&
                    baseline.angularDistance(unread_suffix) == 0,
                "The online estimator used samples outside the lookahead");
        {
            std::ofstream out(path);
            out << '[';
            for (int i = 0; i <= 2000; ++i) {
                if (i)
                    out << ',';
                out << '[' << i * 5 << ",0,0,0,0,0,-9.81]";
            }
            out << ']';
        }
        config.offsets = {{0, 50}};
        config.delay_ms = 150;
        config.max_smoothness_ms = 500;
        auto target_with_future_rate = [&](double future_rate, double delay) {
            {
                std::ofstream out(path);
                out << '[';
                for (int i = 0; i <= 400; ++i) {
                    if (i)
                        out << ',';
                    const double gyro_z = i > 100 && i <= 130 ? future_rate : 0;
                    out << '[' << i * 5 << ",0,0," << gyro_z << ",0,0,-9.81]";
                }
                out << ']';
            }
            config.delay_ms = delay;
            eis::ImuJsonReader track(path);
            eis::OnlineStabilizer estimator(config);
            const auto result = estimator.prepare_frame(550, track);
            return result;
        };
        const auto still_future = target_with_future_rate(0, 150);
        const auto moving_future = target_with_future_rate(5, 150);
        check(still_future.angularDistance(moving_future) > 0.001,
                "Admitted future IMU motion did not affect the target orientation");
        check(still_future.angularDistance(target_with_future_rate(5, 0)) == 0,
                "Zero lookahead used future IMU");

        {
            std::ofstream out(path);
            out << '[';
            for (int i = 0; i <= 2000; ++i) {
                if (i)
                    out << ',';
                out << '[' << i * 5 << ",0,0,0,0,0,-9.81]";
            }
            out << ']';
        }
        config.offsets = {{0, 10}};
        config.delay_ms = 50;
        config.max_smoothness_ms = 100;
        eis::ImuJsonReader reader(path);
        eis::OnlineStabilizer online(config);
        for (int frame = 0; frame <= 300; ++frame) {
            auto q = online.prepare_frame(frame * (1000.0 / 30), reader);
            if (q.angularDistance(Eigen::Quaterniond::Identity()) >= 1e-12)
                throw std::runtime_error("Stationary attitude drift " +
                                        std::to_string(q.angularDistance(Eigen::Quaterniond::Identity())));
            check(online.poses().size() <= 120, "Gyroflow pose history exceeded its bounded window");
            if (frame > 30)
                check(online.poses().size() > 80, "Gyroflow smoothing discarded its configured history");
        }
        online.prepare_frame(10100, reader);
        check(online.poses().back().time_ms == 10000, "EOF did not retain the last available pose");

        std::filesystem::remove(path);
        return 0;
    } catch (const std::exception &error) {
        std::filesystem::remove(path);
        std::cerr << error.what() << '\n';
        return 1;
    }
}
