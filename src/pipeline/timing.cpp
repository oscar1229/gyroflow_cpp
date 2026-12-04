// SPDX-License-Identifier: GPL-3.0-or-later
#include "pipeline/timing.hpp"
#include <iomanip>
#include <ostream>

namespace eis {

void StageTimes::add(const StageTimes &frame) {
    for (std::size_t i = 0; i < ms.size(); ++i)
        ms[i] += frame.ms[i];
}

void StageTimes::report(std::ostream &out, int frames, bool optical, bool display, bool gpu_timed) const {
    out << "Stabilization timing (" << frames << " completed frames)\n";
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

    print(Stage::Imu, "IMU synchronization and sample reading");
    print(Stage::Fusion, "VQF attitude estimation");
    print(Stage::Smoothing, "Trajectory smoothing and interpolation");
    if (optical)
        print(Stage::Optical, "Optical correction");
    print(Stage::Rows, "Rolling-shutter matrices and crop");
    if (!display) {
        print(Stage::Map, "CPU fisheye mapping");
        print(Stage::Sampling, "CPU Lanczos4 resampling");
    } else if (gpu_timed) {
        print(Stage::GpuRemap, "GPU fisheye mapping and bilinear resampling");
    } else {
        out << "  GPU timestamp queries unavailable on this queue\n";
    }
    out << (display && !gpu_timed ? "  CPU subtotal: " : "  Stabilization total: ")
        << total / frames << " ms/frame (" << total << " ms total)\n";
    out.flags(flags);
    out.precision(precision);
}

} // namespace eis
