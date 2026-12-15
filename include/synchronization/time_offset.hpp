// SPDX-License-Identifier: GPL-3.0-or-later
#ifndef TIME_OFFSET_HPP
#define TIME_OFFSET_HPP

#include "input/config.hpp"

namespace eis {

double motion_time(const Config &config, double video_ms);

} // namespace eis

#endif  // TIME_OFFSET_HPP
