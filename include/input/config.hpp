// SPDX-License-Identifier: GPL-3.0-or-later
#ifndef CONFIG_HPP
#define CONFIG_HPP

#include <Eigen/Core>
#include <array>
#include <filesystem>  // NOLINT(build/c++17) Required by the C++17 path API.
#include <vector>

namespace eis {

struct Offset {
    double imu_time_ms;
    double video_minus_imu_ms;
};

struct Config {
    int input_width, input_height, output_width, output_height;
    double fx, fy, cx, cy;
    std::array<double, 4> distortion;
    double readout_ms, zoom;
    double adaptive_zoom_window_ms = 0;
    double zoom_step_percent = 0;
    double pose_response_ms = 0;
    double smoothness = 0.5;
    double direction_window_ms = 0;
    double smoothness_pitch = 0.5;
    double smoothness_yaw = 0.5;
    double smoothness_roll = 0.5;
    double max_smoothness_ms = 1000;
    double alpha_0_1s_ms = 100;
    Eigen::Vector3d gyro_bias_rad_s;
    std::vector<Offset> offsets;
    double imu_hz = 0;
    double delay_ms = 0;
    double fps = 0;
    double field_limit;
    double bitrate_mbps = 24;
    bool per_axis = false;
    bool second_pass = true;
    bool optical_correction = false;
};

enum class RenderMode { Video, Display };

struct RunConfig {
    Config processing;
    RenderMode render_mode = RenderMode::Video;
    bool profile_stabilization = false;
    bool zero_copy = true; // Prefer DMA-BUF interop for hardware preview.
    bool hardware_decode = true; // Prefer a supported decoder for preview.
    std::filesystem::path input_video, output_video, imu_json;
    int frame_limit = 0;
};

RunConfig load_run_config(const std::filesystem::path &path);

} // namespace eis

#endif  // CONFIG_HPP
