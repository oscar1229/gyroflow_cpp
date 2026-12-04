// SPDX-License-Identifier: GPL-3.0-or-later
#include "pipeline/timing.hpp"
#include <iomanip>
#include <ostream>

namespace eis {

void StageTimes::add(const StageTimes &frame) {
    for (std::size_t i = 0; i < ms.size(); ++i)
        ms[i] += frame.ms[i];
}

void StageTimes::report(std::ostream &out, int frames, bool optical, bool display, int gpu_timed_frames, double loop_ms) const {
    out << "Processing wall-time breakdown (" << frames << " completed frames)\n";
    if (frames == 0)
        return;

    const auto flags = out.flags();
    const auto precision = out.precision();
    out << std::fixed << std::setprecision(4);
    double total = 0;
    auto print = [&](Stage stage, const char *name) {
        const double value = ms[static_cast<std::size_t>(stage)];
        total += value;
        out << "  " << name << ": " << value / frames << " ms/frame (" << value << " ms total)\n";
    };

    print(Stage::Demux, "Demux/read packets");
    print(Stage::DecodeSend, "Decoder send/flush");
    print(Stage::DecodeReceive, "Decoder receive");
    print(Stage::Imu, "IMU synchronization and sample reading");
    print(Stage::Fusion, "VQF attitude estimation");
    print(Stage::Smoothing, "Trajectory smoothing and interpolation");
    if (optical)
        print(Stage::Optical, "Optical correction");
    print(Stage::Rows, "Rolling-shutter matrices and crop");
    if (!display) {
        print(Stage::Map, "CPU fisheye mapping");
        print(Stage::Sampling, "CPU Lanczos4 resampling");
        print(Stage::EncodeSend, "Encoder send/flush");
        print(Stage::EncodeReceive, "Encoder receive");
        print(Stage::Mux, "Mux/write packets");
        print(Stage::Finalize, "Finalize output file");
    } else {
        print(Stage::PreviousFence, "Wait for previous display submission");
        print(Stage::UploadY, "Upload Y plane");
        print(Stage::UploadUV, "Upload chroma plane(s)");
        print(Stage::UploadRows, "Upload row matrices and frame parameters");
        print(Stage::TextureTransfer, "Staging to textures (submit-to-fence wall time)");
        print(Stage::Pace, "Playback pacing sleep");
        print(Stage::Acquire, "Acquire swapchain image");
        print(Stage::GpuFence, "GPU warp (submit-to-fence wall time, upper bound)");
        print(Stage::Present, "Submit conversion/copy and present (host calls)");
    }
    out << "  Other loop work (events, bookkeeping, etc.): " << (loop_ms - total) / frames << " ms/frame\n";
    out << "  Full processing period: " << loop_ms / frames << " ms/frame\n";
    if (display) {
        out << "  GPU warp (device timestamps, diagnostic only; not added): ";
        if (gpu_timed_frames)
            out << ms[static_cast<std::size_t>(Stage::GpuRemap)] / gpu_timed_frames << " ms/frame";
        else
            out << "unavailable";
        out << " (" << gpu_timed_frames << '/' << frames << " valid)\n";
    }
    out.flags(flags);
    out.precision(precision);
}

} // namespace eis
