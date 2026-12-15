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

nlohmann::json const &section(const nlohmann::json &j, const char *name) {
    const auto &value = j.at(name);
    require(value.is_object(), std::string(name) + " must be an object");
    return value;
}

Config parse_config(const nlohmann::json &j) {
    const auto &timing = section(j, "timing");
    const auto &synchronization = section(j, "synchronization");
    const auto &imu = section(j, "imu");
    const auto &camera = section(j, "camera");
    const auto &stabilization = section(j, "stabilization");
    const auto &smoothing = section(stabilization, "smoothing");
    const auto &output = section(j, "output");
    const auto &encoding = section(j, "encoding");

    require(camera.at("lens_model") == "opencv_fisheye", "Only opencv_fisheye is supported");
    require(camera.at("readout_direction") == "top_to_bottom", "Only top_to_bottom readout is supported");
    require(imu.at("axes") == "camera_right_down_forward", "Unsupported IMU axes");
    require(imu.at("units") == "rad/s", "IMU must use rad/s");

    Config c{};
    c.fps = number(timing.at("video_fps"));
    c.imu_hz = number(imu.at("sample_rate_hz"));
    c.delay_ms = number(synchronization.at("lookahead_ms"));
    c.optical_correction = stabilization.value("optical_correction", false);
    c.bitrate_mbps = number(encoding.value("bitrate_mbps", nlohmann::json(c.bitrate_mbps)));
    require(c.fps > 0 && c.fps <= 240 && c.imu_hz > 0 && std::isfinite(1 / c.imu_hz) && c.delay_ms >= 0,
            "Invalid online timing");
    require(c.bitrate_mbps > 0 && c.bitrate_mbps <= 1000, "Invalid bitrate");

    c.input_width = dimension(camera.at("input_width"));
    c.input_height = dimension(camera.at("input_height"));
    c.output_width = dimension(output.at("width"));
    c.output_height = dimension(output.at("height"));
    require(c.output_width % 2 == 0 && c.output_height % 2 == 0, "Output dimensions must be even");

    c.fx = number(camera.at("fx"));
    c.fy = number(camera.at("fy"));
    c.cx = number(camera.at("cx"));
    c.cy = number(camera.at("cy"));
    require(c.fx > 0 && c.fy > 0, "Focal lengths must be positive");

    auto d = camera.at("distortion");
    require(d.is_array() && d.size() == 4, "Need four fisheye coefficients");
    for (size_t i = 0; i < 4; ++i)
        c.distortion[i] = number(d[i]);

    c.readout_ms = number(camera.at("readout_ms"));
    const auto algorithm = smoothing.at("algorithm");
    require(algorithm.is_string(), "stabilization.smoothing.algorithm must be a string");
    const auto algorithm_name = algorithm.get<std::string>();
    require(algorithm_name == "gyroflow_default", "Only gyroflow_default smoothing is supported");
    c.smoothness = number(smoothing.value("smoothness", nlohmann::json(c.smoothness)));
    c.direction_window_ms = number(smoothing.value("direction_window_ms", nlohmann::json(0)));
    require(c.direction_window_ms >= 0, "Direction window must be non-negative");
    c.smoothness_pitch = number(smoothing.value("smoothness_pitch", nlohmann::json(c.smoothness_pitch)));
    c.smoothness_yaw = number(smoothing.value("smoothness_yaw", nlohmann::json(c.smoothness_yaw)));
    c.smoothness_roll = number(smoothing.value("smoothness_roll", nlohmann::json(c.smoothness_roll)));
    c.max_smoothness_ms =
        number(smoothing.value("max_smoothness_ms", nlohmann::json(c.max_smoothness_ms)));
    c.alpha_0_1s_ms =
        number(smoothing.value("alpha_0_1s_ms", nlohmann::json(c.alpha_0_1s_ms)));
    c.per_axis = smoothing.value("per_axis", false);
    c.second_pass = smoothing.value("second_pass", true);
    c.zoom = number(stabilization.at("zoom"));
    c.adaptive_zoom_window_ms = number(stabilization.value("adaptive_zoom_window_ms", nlohmann::json(0)));
    require(c.adaptive_zoom_window_ms >= 0, "Adaptive zoom window must be non-negative");
    c.zoom_step_percent = number(stabilization.value("zoom_step_percent", nlohmann::json(0)));
    require(c.zoom_step_percent >= 0, "Zoom step must be non-negative");
    c.pose_response_ms = number(stabilization.value("pose_response_ms", nlohmann::json(0)));
    require(c.pose_response_ms >= 0, "Pose response must be non-negative");
    c.field_limit = number(camera.at("field_limit"));
    require(c.readout_ms >= 0 && c.readout_ms < 100, "Readout must be in [0, 100) ms");
    require(c.smoothness >= 0.001 && c.smoothness <= 1 && c.smoothness_pitch >= 0.001 &&
                c.smoothness_pitch <= 1 && c.smoothness_yaw >= 0.001 && c.smoothness_yaw <= 1 &&
                c.smoothness_roll >= 0.001 && c.smoothness_roll <= 1,
            "Gyroflow smoothness must be in [0.001, 1]");
    require(c.max_smoothness_ms >= 100 && c.max_smoothness_ms <= 5000 &&
                c.alpha_0_1s_ms >= 10 && c.alpha_0_1s_ms <= 1000,
            "Gyroflow smoothing time constants must be in milliseconds within their supported ranges");
    require(c.zoom >= 1 && c.zoom <= 10, "Zoom must be in [1, 10]");
    require(c.field_limit > 0, "Invalid field limit");

    auto bias = imu.at("gyro_bias_rad_s");
    require(bias.is_array() && bias.size() == 3, "Need three bias components");
    c.gyro_bias_rad_s = {number(bias[0]), number(bias[1]), number(bias[2])};

    auto offsets = synchronization.at("offsets_ms");
    require(offsets.is_array(), "synchronization.offsets_ms must be an array");
    for (const auto &o : offsets) {
        require(o.is_array() && o.size() == 2, "Offset must be [imu_time_ms, video_minus_imu_ms]");
        Offset next{number(o[0]), number(o[1])};
        if (!c.offsets.empty()) {
            const auto &prev = c.offsets.back();
            require(next.imu_time_ms > prev.imu_time_ms && next.imu_time_ms + next.video_minus_imu_ms >
                                                                prev.imu_time_ms + prev.video_minus_imu_ms,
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
    auto resolve = [&](const nlohmann::json &section, const char *key, const char *name) {
        const auto &value = section.at(key);
        require(value.is_string() && !value.get<std::string>().empty(),
                std::string(name) + " must be a non-empty path");
        return (base / value.get<std::string>()).lexically_normal();
    };

    const auto &input = section(j, "input");
    const auto &output = section(j, "output");
    const auto &processing = section(j, "processing");
    RunConfig run;
    run.profile_stabilization = processing.value("profile_stabilization", false);
    run.zero_copy = processing.value("zero_copy", true);
    run.hardware_decode = processing.value("hardware_decode", true);
    run.input_video = resolve(input, "video", "input.video");
    const auto mode_value = output.at("mode");
    require(mode_value.is_string(), "output.mode must be a string");
    const auto mode = mode_value.get<std::string>();
    require(mode == "video" || mode == "display", "render_mode must be video or display");
    run.render_mode = mode == "display" ? RenderMode::Display : RenderMode::Video;
    if (run.render_mode == RenderMode::Video)
        run.output_video = resolve(output, "video", "output.video");
    run.imu_json = resolve(input, "imu_json", "input.imu_json");

    auto limit = processing.value("frame_limit", nlohmann::json(0));
    require(limit.is_number_integer() && number(limit) >= 0 &&
                number(limit) <= std::numeric_limits<int>::max(),
            "frame_limit must be an integer in [0, 2147483647] (0 means the whole video)");
    run.frame_limit = limit.get<int>();
    run.processing = parse_config(j);
    return run;
}

} // namespace eis
