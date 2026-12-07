// SPDX-License-Identifier: GPL-3.0-or-later
#include "sampling/lanczos4.hpp"
#include <cmath>
#include <iostream>
#include <limits>
#include <stdexcept>

int main() {
    try {
        cv::Mat source(8, 8, CV_8U);
        for (int y = 0; y < 8; ++y)
            for (int x = 0; x < 8; ++x)
                source.at<unsigned char>(y, x) = x + 8 * y;

        for (int y = 0; y < 8; ++y)
            for (int x = 0; x < 8; ++x)
                if (eis::sample_lanczos4(source, x, y, 128) != source.at<unsigned char>(y, x))
                    throw std::runtime_error("Integer identity mapping differs");

        // The midpoint of this linear ramp is 31.5 before conversion to an 8-bit pixel.
        if (std::abs(eis::sample_lanczos4(source, 3.5f, 3.5f, 128) - 31.5) > 0.5)
            throw std::runtime_error("Unexpected midpoint interpolation");

        if (eis::sample_lanczos4(source, -99999, -99999, 128) != 128 ||
            eis::sample_lanczos4(source, std::numeric_limits<float>::quiet_NaN(), 0, 128) != 128)
            throw std::runtime_error("Background handling differs");
        std::cout << "Lanczos4 identity, interpolation and boundary checks passed\n";
        return 0;
    } catch (const std::exception &e) {
        std::cerr << e.what() << '\n';
        return 1;
    }
}
