// SPDX-License-Identifier: GPL-3.0-or-later
#pragma once

#include <opencv2/core.hpp>

namespace eis {

unsigned char sample_lanczos4(const cv::Mat &source, float x, float y, unsigned char background);

void remap_lanczos4(const cv::Mat &source, cv::Mat &target, const cv::Mat &x, const cv::Mat &y,
                    unsigned char background);

} // namespace eis
