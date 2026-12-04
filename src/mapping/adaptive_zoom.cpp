// SPDX-License-Identifier: GPL-3.0-or-later
#include "mapping/adaptive_zoom.hpp"
#include "lens/fisheye.hpp"
#include "mapping/gyroflow_map.hpp"
#include "mapping/rolling_shutter.hpp"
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

    double low = floor, high = std::max(floor, widest_fov_);
    for (int i = 0; i < 15; ++i) {
        const double mid = (low + high) / 2;
        if (fits(c, rows, mid))
            low = mid;
        else
            high = mid;
    }
    // Three source-width-scaled pixels per side, as in Gyroflow's zooming pass.
    const double margin = 6 / std::min(double(c.input_width), virtual_height(c));
    const double measured = std::max(floor, low - margin);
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

} // namespace eis
