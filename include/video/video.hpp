// SPDX-License-Identifier: GPL-3.0-or-later
#ifndef VIDEO_HPP
#define VIDEO_HPP

#include "input/config.hpp"
#include <chrono>

namespace eis {

struct RunResult {
    int frames;
    std::chrono::steady_clock::time_point loop_start, loop_end;
};
RunResult render_yuv(const RunConfig &run);

} // namespace eis

#endif  // VIDEO_HPP
