// SPDX-License-Identifier: GPL-3.0-or-later
#include "input/config.hpp"
#include <cmath>
#include <fstream>
#include <limits>
#include <nlohmann/json.hpp>
#include <stdexcept>
#include <string>

namespace eis {

namespace {

void require(bool condition, const std::string &message) {
    if (!condition)
        throw std::runtime_error(message);
}

double number(const nlohmann::json &value) {
    require(value.is_number(), "Expected a JSON number");
    double n = value.get<double>();
    require(std::isfinite(n), "Config contains a non-finite number");
    return n;
}

int dimension(const nlohmann::json &value) {
    double n = number(value);
    require(n >= 2 && n <= 8192 && n == std::floor(n), "Dimension must be an integer in [2, 8192]");
    return static_cast<int>(n);
}

nlohmann::json read_config(const std::filesystem::path &path) {
    std::ifstream file(path);
    require(file.good(), "Cannot open config: " + path.string());
    return nlohmann::json::parse(file);
}

Config parse_config(const nlohmann::json &j) {
    require(j.at("lens_model") == "opencv_fisheye", "Only opencv_fisheye is supported");
    require(j.at("readout_direction") == "top_to_bottom", "Only top_to_bottom readout is supported");
    require(j.at("gyro_axes") == "camera_right_down_forward", "Unsupported IMU axes");
    require(j.at("gyro_units") == "rad/s", "IMU must use rad/s");

    Config c{};
    c.fps = number(j.at("fps"));
    c.imu_hz = number(j.at("imu_hz"));
    c.delay_ms = number(j.at("delay_ms"));
    c.optical_correction = j.value("optical_correction", false);
    c.gyroflow_smoothing = j.contains("smoothness") || j.contains("smoothness_pitch") ||
                           j.contains("smoothness_yaw") || j.contains("smoothness_roll") ||
                           j.contains("max_smoothness") || j.contains("alpha_0_1s") ||
                           j.contains("per_axis") || j.contains("second_pass");
    c.bitrate_mbps = number(j.value("bitrate_mbps", nlohmann::json(c.bitrate_mbps)));
    require(c.fps > 0 && c.fps <= 240 && c.imu_hz > 0 && std::isfinite(1 / c.imu_hz) && c.delay_ms >= 0,
            "Invalid online timing");
    require(c.bitrate_mbps > 0 && c.bitrate_mbps <= 1000, "Invalid bitrate");

    c.input_width = dimension(j.at("input_width"));
    c.input_height = dimension(j.at("input_height"));
    c.output_width = dimension(j.at("output_width"));
    c.output_height = dimension(j.at("output_height"));
    require(c.output_width % 2 == 0 && c.output_height % 2 == 0, "Output dimensions must be even");

    c.fx = number(j.at("fx"));
    c.fy = number(j.at("fy"));
    c.cx = number(j.at("cx"));
    c.cy = number(j.at("cy"));
    require(c.fx > 0 && c.fy > 0, "Focal lengths must be positive");

    auto d = j.at("distortion");
    require(d.is_array() && d.size() == 4, "Need four fisheye coefficients");
    for (size_t i = 0; i < 4; ++i)
        c.distortion[i] = number(d[i]);

    c.readout_ms = number(j.at("readout_ms"));
    c.smoothing_seconds = number(j.value("smoothing_seconds", nlohmann::json(c.smoothing_seconds)));
    c.smoothness = number(j.value("smoothness", nlohmann::json(c.smoothness)));
    c.smoothness_pitch = number(j.value("smoothness_pitch", nlohmann::json(c.smoothness_pitch)));
    c.smoothness_yaw = number(j.value("smoothness_yaw", nlohmann::json(c.smoothness_yaw)));
    c.smoothness_roll = number(j.value("smoothness_roll", nlohmann::json(c.smoothness_roll)));
    c.max_smoothness = number(j.value("max_smoothness", nlohmann::json(c.max_smoothness)));
    c.alpha_0_1s = number(j.value("alpha_0_1s", nlohmann::json(c.alpha_0_1s)));
    c.per_axis = j.value("per_axis", false);
    c.second_pass = j.value("second_pass", true);
    c.zoom = number(j.at("zoom"));
    c.field_limit = number(j.at("field_limit"));
    require(c.readout_ms >= 0 && c.readout_ms < 100, "Readout must be in [0, 100) ms");
    require(c.smoothing_seconds >= 0 && c.smoothing_seconds <= 10, "Smoothing must be in [0, 10] seconds");
    require(c.smoothness >= 0.001 && c.smoothness <= 1 && c.smoothness_pitch >= 0.001 &&
                c.smoothness_pitch <= 1 && c.smoothness_yaw >= 0.001 && c.smoothness_yaw <= 1 &&
                c.smoothness_roll >= 0.001 && c.smoothness_roll <= 1,
            "Gyroflow smoothness must be in [0.001, 1]");
    require(c.max_smoothness >= 0.1 && c.max_smoothness <= 5 &&
                c.alpha_0_1s >= 0.01 && c.alpha_0_1s <= 1,
            "Gyroflow time constants are outside their supported ranges");
    require(c.zoom >= 1 && c.zoom <= 10, "Zoom must be in [1, 10]");
    require(c.field_limit > 0, "Invalid field limit");

    auto bias = j.at("gyro_bias_rad_s");
    require(bias.is_array() && bias.size() == 3, "Need three bias components");
    c.gyro_bias_rad_s = {number(bias[0]), number(bias[1]), number(bias[2])};

    auto offsets = j.at("offsets");
    require(offsets.is_array(), "Offsets must be an array");
    for (const auto &o : offsets) {
        require(o.is_array() && o.size() == 2, "Offset must be [motion_ms, video_minus_motion_ms]");
        Offset next{number(o[0]), number(o[1])};
        if (!c.offsets.empty()) {
            const auto &prev = c.offsets.back();
            require(next.motion_ms > prev.motion_ms && next.motion_ms + next.video_minus_motion_ms >
                                                           prev.motion_ms + prev.video_minus_motion_ms,
                    "Offset anchors must increase on both timelines");
        }
        c.offsets.push_back(next);
    }
    return c;
}

} // namespace

RunConfig load_run_config(const std::filesystem::path &path) {
    auto j = read_config(path);
    auto base = std::filesystem::absolute(path).parent_path();
    auto resolve = [&](const char *key) {
        const auto &value = j.at(key);
        require(value.is_string() && !value.get<std::string>().empty(),
                std::string(key) + " must be a non-empty path");
        return (base / value.get<std::string>()).lexically_normal();
    };

    RunConfig run;
    run.profile_stabilization = j.value("profile_stabilization", false);
    run.input_video = resolve("input_video");
    const auto mode = j.value("render_mode", std::string("video"));
    require(mode == "video" || mode == "display", "render_mode must be video or display");
    run.render_mode = mode == "display" ? RenderMode::Display : RenderMode::Video;
    if (run.render_mode == RenderMode::Video)
        run.output_video = resolve("output_video");
    run.imu_json = resolve("imu_json");

    auto limit = j.value("frame_limit", nlohmann::json(0));
    require(limit.is_number_integer() && number(limit) >= 0 &&
                number(limit) <= std::numeric_limits<int>::max(),
            "frame_limit must be an integer in [0, 2147483647] (0 means the whole video)");
    run.frame_limit = limit.get<int>();
    run.processing = parse_config(j);
    return run;
}

} // namespace eis
