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

} // namespace

int main(int argc, char **argv) {
    if (argc != 3)
        return 2;

    auto scratch = std::filesystem::absolute(argv[2]);
    try {
        auto fixture = std::filesystem::absolute(argv[1]);
        std::ifstream input(fixture);
        auto json = nlohmann::json::parse(input);
        json["input_video"] = "../input video.mp4";
        json["render_mode"] = "video";
        json["output_video"] = "results/output.mp4";
        json["frame_limit"] = 10;

        auto write = [&]() { std::ofstream(scratch) << json.dump(2); };
        write();
        auto run = eis::load_run_config(scratch);
        auto base = scratch.parent_path();
        check(run.input_video == (base / "../input video.mp4").lexically_normal(),
              "Input path must be relative to the config directory");
        check(run.output_video == base / "results/output.mp4", "Incorrect output path");
        check(run.frame_limit == 10, "Frame limit was ignored");
        check(run.processing.gyroflow_smoothing, "The example must select Gyroflow Default smoothing");
        check(run.processing.smoothness == 0.5 && run.processing.max_smoothness == 1.0 &&
                  run.processing.alpha_0_1s == 0.1,
              "The example must use Gyroflow Default smoothing parameters");
        check(!run.processing.optical_correction, "Optical correction must be off in the example");
        check(run.processing.output_width == 1920 && run.processing.output_height == 1080,
              "Output resolution was ignored");

        json["input_video"] = (base / "absolute.mp4").string();
        json.erase("render_mode");
        json.erase("profile_stabilization");
        json.erase("frame_limit");
        json.erase("optical_correction");
        write();
        run = eis::load_run_config(scratch);
        check(run.input_video == base / "absolute.mp4", "Absolute path changed");
        check(run.render_mode == eis::RenderMode::Video, "Missing render_mode must save video");
        check(!run.profile_stabilization, "Profiling should be opt-in for existing configs");
        check(run.frame_limit == 0, "Absent frame limit must mean the whole video");
        check(!run.processing.optical_correction, "Absent optical_correction must default to off");

        json.erase("smoothing_seconds");
        json["smoothness"] = 0.65;
        json["max_smoothness"] = 1.2;
        json["alpha_0_1s"] = 0.08;
        write();
        run = eis::load_run_config(scratch);
        check(run.processing.gyroflow_smoothing, "Gyroflow smoothing parameters did not select Gyroflow mode");
        check(run.processing.smoothness == 0.65 && run.processing.max_smoothness == 1.2 &&
                  run.processing.alpha_0_1s == 0.08,
              "Gyroflow smoothing parameters were not read");
        check(!run.processing.per_axis && run.processing.second_pass,
              "Gyroflow Default parameters did not use their original defaults");

        json.erase("smoothness");
        json.erase("smoothness_pitch");
        json.erase("smoothness_yaw");
        json.erase("smoothness_roll");
        json.erase("max_smoothness");
        json.erase("alpha_0_1s");
        json.erase("per_axis");
        json.erase("second_pass");
        json["smoothing_seconds"] = 0.15;
        write();
        check(!eis::load_run_config(scratch).processing.gyroflow_smoothing,
              "Legacy smoothing_seconds must select the legacy smoother");

        json["optical_correction"] = true;
        write();
        check(eis::load_run_config(scratch).processing.optical_correction, "Optical correction was not enabled");

        auto reject = [&]() {
            write();
            bool rejected = false;
            try {
                eis::load_run_config(scratch);
            } catch (const std::exception &) {
                rejected = true;
            }
            check(rejected, "Accepted invalid run config");
        };
        json["render_mode"] = "display";
        json["profile_stabilization"] = true;
        json.erase("output_video");
        write();
        run = eis::load_run_config(scratch);
        check(run.profile_stabilization, "Profiling flag was ignored");
        check(run.render_mode == eis::RenderMode::Display && run.output_video.empty(),
              "Display must work without an output path");
        json["render_mode"] = "unknown";
        json["output_video"] = "output.mp4";
        reject();
        json["render_mode"] = "video";
        json["optical_correction"] = "true";
        reject();
        json.erase("optical_correction");
        for (const auto &bad :
             {nlohmann::json(-1), nlohmann::json(1.5), nlohmann::json("10"), nlohmann::json(2147483648LL)}) {
            json["frame_limit"] = bad;
            reject();
        }

        json["frame_limit"] = 0;
        json["output_width"] = 1919;
        reject();
        json["output_width"] = 1920;
        json["output_video"] = "";
        reject();
        json["output_video"] = "output.mp4";
        json["delay_ms"] = -1;
        reject();
        json["delay_ms"] = 0;
        json.erase("input_video");
        reject();

        std::filesystem::remove(scratch);
        std::cout << "Run config paths, resolution, frame limit and validation passed\n";
        return 0;
    } catch (const std::exception &error) {
        std::filesystem::remove(scratch);
        std::cerr << error.what() << '\n';
        return 1;
    }
}
