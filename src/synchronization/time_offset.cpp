// SPDX-License-Identifier: GPL-3.0-or-later
#include "synchronization/time_offset.hpp"
#include <algorithm>

namespace eis {

double motion_time(const Config &c, double video_ms) {
    if (c.offsets.empty())
        return video_ms;

    auto video_time = [](const Offset &o) { return o.motion_ms + o.video_minus_motion_ms; };
    auto hi = std::lower_bound(c.offsets.begin(), c.offsets.end(), video_ms,
                               [&](const Offset &o, double t) { return video_time(o) < t; });

    // shortcut: endpoint offsets are held constant; add a clock model for longer recordings.
    if (hi == c.offsets.begin())
        return video_ms - hi->video_minus_motion_ms;
    if (hi == c.offsets.end())
        return video_ms - c.offsets.back().video_minus_motion_ms;

    auto lo = hi - 1;
    double f = (video_ms - video_time(*lo)) / (video_time(*hi) - video_time(*lo)); // 百分比
    return lo->motion_ms + f * (hi->motion_ms - lo->motion_ms);
}

} // namespace eis
