// SPDX-License-Identifier: GPL-3.0-or-later
#include "mapping/gyroflow_map.hpp"
#include "lens/fisheye.hpp"
#include "mapping/rolling_shutter.hpp"
#include <algorithm>
#include <cmath>

namespace eis {

namespace {

using Q = Eigen::Quaterniond;
using V = Eigen::Vector3d;
using M = Eigen::Matrix3d;

cv::Point2d pixel_with_rows(const Config &c, const std::vector<M> &rows, double fov, double x, double y) {
    double vx = x * c.input_width / c.output_width, vy = y * virtual_height(c) / c.output_height;
    V ray((vx - c.input_width / 2.0) * fov / c.fx, (vy - virtual_height(c) / 2) * fov / c.fy, 1);

    auto middle = lens_project(c, rows[rows.size() / 2] * ray);
    long row = std::clamp(std::lround(middle.y), 0L, long(rows.size() - 1));
    return lens_project(c, rows[row] * ray);
}

} // namespace

std::vector<M> rolling_shutter_matrices(const Config &c, const std::vector<Pose> &poses, double t,
                                        const Q &target) {
    if (poses.empty())
        return {M::Identity()};

    const Q left = target.conjugate();
    int count = c.readout_ms > 0 ? c.input_height : 1;

    std::vector<M> rows;
    rows.reserve(count);
    for (int y = 0; y < count; ++y) {
        double time = t - c.readout_ms / 2 + c.readout_ms * y / c.input_height;
        Q q = left * at_video(poses, c, time);
        // Kernel matrices are f32 in Gyroflow, even with f64 trajectory estimation.
        rows.push_back(q.toRotationMatrix().transpose().cast<float>().cast<double>());
    }
    return rows;
}

void make_gyroflow_map(const Config &c, const std::vector<Pose> &poses, double video_ms, const Q &target,
                       cv::Mat &mx, cv::Mat &my) {
    make_gyroflow_map(c, rolling_shutter_matrices(c, poses, video_ms, target), mx, my);
}

void make_gyroflow_map(const Config &c, const std::vector<M> &rows, cv::Mat &mx, cv::Mat &my) {
    const double fov = 1 / c.zoom;
    mx.create(c.output_height, c.output_width, CV_32F);
    my.create(c.output_height, c.output_width, CV_32F);

    cv::parallel_for_(cv::Range(0, c.output_height), [&](const cv::Range &r) {
        for (int y = r.start; y < r.end; ++y)
            for (int x = 0; x < c.output_width; ++x) {
                auto v = pixel_with_rows(c, rows, fov, x, y);
                mx.at<float>(y, x) = v.x;
                my.at<float>(y, x) = v.y;
            }
    });
}

} // namespace eis
