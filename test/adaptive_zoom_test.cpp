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

        config.adaptive_zoom_window_ms = 0;
        eis::AdaptiveZoom fixed(config);
        if (fixed.update(still, 0) != 1/config.zoom || fixed.update(turned, 33) != 1/config.zoom)
            throw std::runtime_error("Fixed zoom must be independent of motion");
    } catch (const std::exception &error) {
        std::cerr << error.what() << '\n';
        return 1;
    }
}
