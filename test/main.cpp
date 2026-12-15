// SPDX-License-Identifier: GPL-3.0-or-later
#include "video/video.hpp"
#include <chrono>
#include <iomanip>
#include <iostream>
#include <stdexcept>

int main(int argc, char **argv) {
    try {
        if (argc != 2) {
            std::cerr << "Usage: imu_stabilizer RUN.json\n";
            return 2;
        }

        const auto start = std::chrono::steady_clock::now();
        auto run = eis::load_run_config(argv[1]);
        const auto &config = run.processing;
        const auto &output = run.output_video;
        std::cerr << "Input: " << run.input_video << '\n';
        if (run.render_mode == eis::RenderMode::Video) {
            if (output.extension() != ".mp4")
                throw std::runtime_error("Output must end in .mp4");
            if (std::filesystem::exists(output))
                throw std::runtime_error("Refusing to overwrite: " + output.string());
            std::cerr << "Output: " << output << ", target bitrate: "
                        << config.bitrate_mbps * 1024 * 1024 / 1e6 << " Mbps\n";
        }
        std::cerr << "Resolution: " << config.output_width << 'x' << config.output_height
                    << ", frame limit: " << run.frame_limit << " (0 = whole video)\n";
        std::cerr << "IMU: " << run.imu_json << "\nNominal input rates: " << config.fps
                    << " fps, " << config.imu_hz << " Hz; lookahead: " << config.delay_ms << " ms\n";

        const auto result = eis::render_yuv(run);
        const auto end = std::chrono::steady_clock::now();
        const int frames = result.frames;
        if (frames > 0 && run.profile_stabilization) {
            using Ms = std::chrono::duration<double, std::milli>;
            std::cerr << std::fixed << std::setprecision(3)
                        << "Run wall time: init " << Ms(result.loop_start - start).count()
                        << " ms + processing " << Ms(result.loop_end - result.loop_start).count()
                        << " ms + reporting/teardown " << Ms(end - result.loop_end).count() << " ms\n";
        }
        return 0;
    } catch (const std::exception &error) {
        std::cerr << "Error: " << error.what() << '\n';
        return 1;
    }
}
