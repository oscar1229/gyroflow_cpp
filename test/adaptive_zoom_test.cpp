// SPDX-License-Identifier: GPL-3.0-or-later
#include "mapping/adaptive_zoom.hpp"
#include <Eigen/Geometry>
#include <iostream>
#include <stdexcept>

int main(int argc, char **argv) {
    if (argc != 2)
        return 2;
    try {
        auto config = eis::load_run_config(argv[1]).processing;
        const std::vector<Eigen::Matrix3d> still{Eigen::Matrix3d::Identity()};
        const std::vector<Eigen::Matrix3d> turned{
            Eigen::AngleAxisd(0.35, Eigen::Vector3d::UnitY()).toRotationMatrix()};
        config.adaptive_zoom_window_ms = 4000;
        eis::AdaptiveZoom crop(config);
        const double wide = crop.update(still, 0);
        const double narrow = crop.update(turned, 33);
        const double opening = crop.update(still, 66);
        if (!(wide > 1 && narrow >= 1/config.zoom && narrow < wide && narrow < opening && opening < wide))
            throw std::runtime_error("Expected wider static FOV, immediate contraction and gradual release");

        config.zoom_step_percent = 3;
        eis::AdaptiveZoom joint(config);
        auto rows = still;
        const double start = joint.update_with_pose(rows, 0);
        if (rows != still)
            throw std::runtime_error("First frame orientation changed");
        rows = turned;
        const double limited = joint.update_with_pose(rows, 1000.0 / 30);
        if (start / limited > 1.031 || rows[0].isApprox(turned[0]))
            throw std::runtime_error("Expected pose feedback to reduce the zoom step");
        rows = still;
        joint.update_with_pose(rows, 2000.0 / 30);
        if (rows[0].isApprox(still[0]))
            throw std::runtime_error("Pose correction snapped back in one frame");

        config.pose_response_ms = 40;
        config.offsets.clear();
        eis::AdaptiveZoom responsive(config);
        Eigen::Quaterniond target = Eigen::Quaterniond::Identity();
        const Eigen::Quaterniond pan(Eigen::AngleAxisd(0.01, Eigen::Vector3d::UnitY()));
        for (int i = 0; i < 8; ++i) {
            const double t = i * 1000.0 / 30;
            rows = still;
            responsive.update_with_pose(rows, t, target, {{t, target}});
            if (!rows[0].isApprox(still[0], 1e-9))
                throw std::runtime_error("Constant pan acquired artificial acceleration");
            target = target * pan;
        }

        auto with_preview = responsive;
        auto outside_window = responsive;
        const double now = 8000.0 / 30;
        const Eigen::Quaterniond turn(Eigen::AngleAxisd(0.4, Eigen::Vector3d::UnitY()));
        std::vector<eis::Pose> future{{now, target}, {now + 80, target * turn}};
        auto preview_rows = still;
        auto late_rows = still;
        const double prepared = with_preview.update_with_pose(preview_rows, now, target, future);
        future[1].time_ms = now + config.delay_ms + 1;
        const double unprepared = outside_window.update_with_pose(late_rows, now, target, future);
        if (!(prepared < unprepared && unprepared / prepared < 1.031) || !late_rows[0].isApprox(still[0]))
            throw std::runtime_error("Preview must ease the crop using only covered IMU times");

        rows = still;
        const Eigen::Quaterniond sudden = target * Eigen::Quaterniond(Eigen::AngleAxisd(0.03, Eigen::Vector3d::UnitY()));
        responsive.update_with_pose(rows, now, sudden, {{now, sudden}});
        const Eigen::Quaterniond output = sudden * Eigen::Quaterniond(rows[0]);
        if (!(output.angularDistance(target) < sudden.angularDistance(target)))
            throw std::runtime_error("A sudden target step was passed through in full");

        for (int i = 1; i <= 90; ++i) {
            const double t = now + i * 1000.0 / 30;
            rows = still;
            responsive.update_with_pose(rows, t, sudden, {{t, sudden}});
        }
        if (Eigen::Quaterniond(rows[0]).angularDistance(Eigen::Quaterniond::Identity()) > 1e-3)
            throw std::runtime_error("Camera failed to settle after the pan stopped");

        eis::AdaptiveZoom quiet(config);
        for (int i = 0; i < 10; ++i) {
            const double t = i * 1000.0 / 30;
            rows = still;
            const double fov = quiet.update_with_pose(rows, t, target, {{t, target}, {t + 90, target}});
            if (!rows[0].isApprox(still[0], 1e-9) || std::abs(fov - wide) > 1e-9)
                throw std::runtime_error("Static camera acquired artificial drift or extra crop");
        }

        config.adaptive_zoom_window_ms = 0;
        eis::AdaptiveZoom fixed(config);
        if (fixed.update(still, 0) != 1/config.zoom || fixed.update(turned, 33) != 1/config.zoom)
            throw std::runtime_error("Fixed zoom must be independent of motion");
    } catch (const std::exception &error) {
        std::cerr << error.what() << '\n';
        return 1;
    }
}
