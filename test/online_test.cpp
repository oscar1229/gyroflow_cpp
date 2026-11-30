// SPDX-License-Identifier: GPL-3.0-or-later
#include "input/imu_json.hpp"
#include "pipeline/online_stabilizer.hpp"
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
        config.smoothing_seconds = 0.05;
        config.readout_ms = 10;
        config.offsets = {{0, 10}};
        config.gyro_bias_rad_s.setZero();

        auto target = [&](double in_window, const char *suffix, double delay, bool gyroflow = false) {
            std::ofstream(path) << "[[0,0,0,0,0,0,-9.81],[5,0,0," << in_window
                                << ",0,0,-9.81],[10,0,0," << in_window << ",0,0,-9.81]," << suffix;
            config.delay_ms = delay;
            config.gyroflow_smoothing = gyroflow;
            eis::ImuJsonReader reader(path);
            eis::OnlineStabilizer online(config);
            auto q = online.prepare_frame(10, reader);
            check(online.poses().back().time_ms == delay, "Wrong IMU cutoff after applying clock offset");
            return q;
        };

        auto baseline = target(0, "[15,0,0,0,0,0,9.81]]", 10);
        auto different_suffix = target(0, "[15,0,0,40,0,0,9.81]]", 10);
        auto unread_suffix = target(0, "[15,invalid", 10);
        check(baseline.angularDistance(different_suffix) == 0 &&
                  baseline.angularDistance(unread_suffix) == 0,
              "The online estimator used samples outside the lookahead");
        auto different_future = target(5, "[15,invalid", 10);
        check(baseline.angularDistance(different_future) > 0.001, "In-window future motion had no effect");
        check(baseline.angularDistance(target(5, "[15,invalid", 0)) == 0,
              "Zero lookahead used future IMU");

        auto gyroflow_baseline = target(0, "[15,invalid", 10, true);
        auto gyroflow_outside = target(0, "[15,0,0,40,0,0,9.81]]", 10, true);
        check(gyroflow_baseline.angularDistance(gyroflow_outside) == 0,
              "Gyroflow smoothing used an IMU sample beyond the lookahead");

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
        config.delay_ms = 50;
        config.gyroflow_smoothing = true;
        config.max_smoothness = 0.1;
        eis::ImuJsonReader reader(path);
        eis::OnlineStabilizer online(config);
        for (int frame = 0; frame <= 300; ++frame) {
            auto q = online.prepare_frame(frame * (1000.0 / 30), reader);
            check(q.angularDistance(Eigen::Quaterniond::Identity()) < 1e-12, "Stationary attitude drift");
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
