// SPDX-License-Identifier: GPL-3.0-or-later
#ifndef TIMING_HPP
#define TIMING_HPP

#include <array>
#include <chrono>
#include <cstddef>
#include <iosfwd>

namespace eis {

enum class Stage : std::size_t {
    Imu, Fusion, Smoothing, Optical, Rows, Map, Sampling, GpuRemap, GpuFence,
    Demux, DecodeSend, DecodeReceive, PreviousFence, UploadY, UploadUV, UploadRows, TextureTransfer, Pace, Acquire, Present,
    EncodeSend, EncodeReceive, Mux, Finalize, Count
};

struct StageTimes {
    std::array<double, static_cast<std::size_t>(Stage::Count)> ms{};

    double &operator[](Stage stage) { return ms[static_cast<std::size_t>(stage)]; }

    void add(const StageTimes &frame);
    void report(std::ostream &out, int frames, bool optical, bool display, int gpu_timed_frames, double loop_ms) const;
};

// A null destination (profiling off) also skips both clock reads.
class StageTimer {
public:
    StageTimer(StageTimes *times, Stage stage) : times_(times), stage_(stage) {
        if (times_)
            start_ = Clock::now();
    }

    ~StageTimer() {
        if (times_)
            (*times_)[stage_] += std::chrono::duration<double, std::milli>(Clock::now() - start_).count();
    }

    StageTimer(const StageTimer &) = delete;
    StageTimer &operator=(const StageTimer &) = delete;

private:
    using Clock = std::chrono::steady_clock;
    StageTimes *times_;
    Stage stage_;
    Clock::time_point start_;
};

// Time host calls, including calls that return EAGAIN or EOF.
template <class F>
decltype(auto) timed(StageTimes *times, Stage stage, F &&call) {
    StageTimer timer(times, stage);
    return call();
}

} // namespace eis

#endif  // TIMING_HPP
