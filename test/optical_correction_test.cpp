// SPDX-License-Identifier: GPL-3.0-or-later
#include "motion/optical_correction.hpp"
#include <iostream>
#include <opencv2/imgproc.hpp>
#include <stdexcept>

namespace {

void check(bool ok, const char *message) {
    if (!ok)
        throw std::runtime_error(message);
}

} // namespace

int main() {
    try {
        eis::Config config{};
        config.fx = config.fy = 220;
        config.cx = 320;
        config.cy = 240;
        config.field_limit = 1.8;
        config.distortion = {0.04, 0.02, -0.004, -0.002};
        eis::OpticalCorrection correction(config);

        cv::Mat first(480, 640, CV_8U), rotated;
        cv::RNG rng(42);
        rng.fill(first, cv::RNG::UNIFORM, 0, 256);
        cv::GaussianBlur(first, first, cv::Size(9, 9), 1.5);
        cv::warpAffine(first, rotated, cv::getRotationMatrix2D({320, 240}, -2, 1), first.size());

        const Eigen::Quaterniond pose(Eigen::AngleAxisd(0.4, Eigen::Vector3d::UnitX()));
        check(!correction.update(first, pose, pose), "First frame unexpectedly uses optical motion");
        auto adjusted = correction.update(rotated, pose, pose);
        const Eigen::Quaterniond expected =
            pose * Eigen::Quaterniond(Eigen::AngleAxisd(CV_PI / 180, Eigen::Vector3d::UnitZ()));
        check(adjusted && adjusted->angularDistance(expected) < 0.0015,
                "Optical correction did not compensate the known image rotation");

        const cv::Mat blank(first.size(), CV_8U, cv::Scalar(0));
        check(!correction.update(blank, pose, pose), "Optical correction accepted a blank frame");
        check(!correction.update(first, std::nullopt, pose), "Optical correction accepted a missing IMU pose");
        check(!correction.update(rotated, pose, pose), "Optical correction tracked across an IMU gap");
        return 0;
    } catch (const std::exception &error) {
        std::cerr << error.what() << '\n';
        return 1;
    }
}
