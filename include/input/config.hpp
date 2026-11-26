// SPDX-License-Identifier: GPL-3.0-or-later
#pragma once

#include <Eigen/Core>
#include <array>
#include <filesystem>
#include <vector>

namespace eis {

struct Offset {
    double motion_ms;
    double video_minus_motion_ms;
};

struct Config {
    int input_width, input_height, output_width, output_height;
    double fx, fy, cx, cy;
    std::array<double, 4> distortion;
    double readout_ms, smoothing_seconds, zoom;
    Eigen::Vector3d gyro_bias_rad_s;
    std::vector<Offset> offsets;
    double imu_hz = 0;
    double delay_ms = 0;
    double fps = 0;
    double field_limit;
    double bitrate_mbps = 24;
    bool optical_correction = false;
};

enum class RenderMode { Video, Display };

struct RunConfig {
    Config processing;
    RenderMode render_mode = RenderMode::Video;
    bool profile_stabilization = false;
    std::filesystem::path input_video, output_video, imu_json;
    int frame_limit = 0;
};

RunConfig load_run_config(const std::filesystem::path &path);

} // namespace eis
