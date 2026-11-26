// SPDX-License-Identifier: GPL-3.0-or-later
#include "video/video.hpp"
#include <iostream>
#include <stdexcept>

int main(int argc, char **argv) {
    try {
        if (argc != 2) {
            std::cerr << "Usage: imu_stabilizer RUN.json\n";
            return 2;
        }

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

        return eis::render_yuv(run);
    } catch (const std::exception &error) {
        std::cerr << "Error: " << error.what() << '\n';
        return 1;
    }
}
