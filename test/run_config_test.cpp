// SPDX-License-Identifier: GPL-3.0-or-later
#include "input/config.hpp"
#include <fstream>
#include <iostream>
#include <nlohmann/json.hpp>
#include <stdexcept>

namespace {

void check(bool condition, const char *message) {
    if (!condition)
        throw std::runtime_error(message);
}

void require_rejected(const nlohmann::json &json, const std::filesystem::path &path) {
    std::ofstream(path) << json.dump(2);
    bool rejected = false;
    try {
        eis::load_run_config(path);
    } catch (const std::exception &) {
        rejected = true;
    }
    check(rejected, "Accepted invalid grouped config");
}

} // namespace

int main(int argc, char **argv) {
    if (argc != 3)
        return 2;

    const auto scratch = std::filesystem::absolute(argv[2]);
    try {
        std::ifstream input(std::filesystem::absolute(argv[1]));
        auto json = nlohmann::json::parse(input);
        auto base = scratch.parent_path();
        json["input"]["video"] = "../input video.mp4";
        json["output"]["mode"] = "video";
        json["output"]["video"] = "results/output.mp4";
        json["processing"]["frame_limit"] = 10;

        auto write = [&]() { std::ofstream(scratch) << json.dump(2); };
        write();
        auto run = eis::load_run_config(scratch);
        check(run.input_video == (base / "../input video.mp4").lexically_normal(),
                "Input path must be relative to the config directory");
        check(run.imu_json == (base / "../data/gopro6_imu_reference.json").lexically_normal(),
                "IMU path must be relative to the config directory");
        check(run.output_video == (base / "results/output.mp4").lexically_normal(),
                "Output path must be relative to the config directory");
        check(run.frame_limit == 10, "Frame limit was ignored");
        check(run.render_mode == eis::RenderMode::Video, "Video mode was ignored");
        check(run.processing.smoothness == 0.5 && run.processing.max_smoothness_ms == 1000 &&
                    run.processing.alpha_0_1s_ms == 100,
                "Gyroflow parameters were not read");
        check(run.processing.offsets.size() == 7 && run.processing.offsets.front().imu_time_ms == -1000,
                "Millisecond synchronization anchors were not read");
        check(run.processing.gyro_bias_rad_s.isZero(0), "IMU calibration group was ignored");
        check(run.processing.output_width == 1920 && run.processing.output_height == 1080,
                "Output resolution was ignored");

        json["input"]["video"] = (base / "absolute.mp4").string();
        json["processing"].erase("frame_limit");
        json["processing"].erase("profile_stabilization");
        json["processing"].erase("zero_copy");
        json["processing"].erase("hardware_decode");
        json["stabilization"].erase("optical_correction");
        json["stabilization"].erase("pose_response_ms");
        write();
        run = eis::load_run_config(scratch);
        check(run.input_video == base / "absolute.mp4", "Absolute input path changed");
        check(run.frame_limit == 0, "Absent frame_limit must mean the whole video");
        check(run.zero_copy, "Absent zero_copy must prefer DMA-BUF");
        check(run.hardware_decode, "Absent hardware_decode must prefer hardware");
        check(!run.profile_stabilization, "Absent profiling option must default off");
        check(!run.processing.optical_correction, "Absent optical correction must default off");
        check(run.processing.pose_response_ms == 0, "Older configs must retain the original crop controller");

        json["output"]["mode"] = "display";
        json["output"].erase("video");
        json["processing"]["profile_stabilization"] = true;
        json["processing"]["zero_copy"] = false;
        json["processing"]["hardware_decode"] = false;
        write();
        run = eis::load_run_config(scratch);
        check(run.render_mode == eis::RenderMode::Display && run.output_video.empty(),
                "Display mode must not require an output video path");
        check(!run.zero_copy, "zero_copy override ignored");
        check(!run.hardware_decode, "Software decode override was ignored");
        check(run.profile_stabilization, "Profiling option was ignored");

        auto invalid = json;
        invalid["output"]["mode"] = "unknown";
        require_rejected(invalid, scratch);
        invalid = json;
        invalid["stabilization"]["smoothing"]["algorithm"] = "fixed_time_constant";
        require_rejected(invalid, scratch);
        invalid = json;
        invalid["stabilization"]["pose_response_ms"] = -1;
        require_rejected(invalid, scratch);
        invalid = json;
        invalid["processing"]["frame_limit"] = -1;
        require_rejected(invalid, scratch);
        invalid = json;
        invalid["output"]["width"] = 1919;
        require_rejected(invalid, scratch);
        invalid = json;
        invalid["timing"]["video_fps"] = 0;
        require_rejected(invalid, scratch);
        invalid = json;
        invalid["synchronization"]["lookahead_ms"] = -1;
        require_rejected(invalid, scratch);
        invalid = json;
        invalid["input"].erase("video");
        require_rejected(invalid, scratch);

        std::filesystem::remove(scratch);
        std::cout << "Grouped config paths, modes, defaults and validation passed\n";
        return 0;
    } catch (const std::exception &error) {
        std::filesystem::remove(scratch);
        std::cerr << error.what() << '\n';
        return 1;
    }
}
