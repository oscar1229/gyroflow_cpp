// SPDX-License-Identifier: GPL-3.0-or-later
#include "sampling/lanczos4.hpp"
#include <fstream>
#include <iostream>
#include <limits>
#include <nlohmann/json.hpp>
#include <stdexcept>

int main(int argc, char **argv) {
    try {
        if (argc != 2)
            throw std::runtime_error("Need fixture JSON");
        std::ifstream file(argv[1]);
        nlohmann::json data;
        file >> data;
        size_t count = 0;
        for (const auto &sample : data.at("samples")) {
            auto pixels = sample.at("patch").get<std::vector<unsigned char>>();
            if (pixels.size() != 64)
                throw std::runtime_error("Invalid patch");
            cv::Mat patch(8, 8, CV_8U, pixels.data());
            auto actual =
                eis::sample_lanczos4(patch, sample.at("x").get<float>(), sample.at("y").get<float>(), 0);
            if (actual != sample.at("expected").get<unsigned char>())
                throw std::runtime_error("Rust sampling fixture differs");
            ++count;
        }
        if (count < 800)
            throw std::runtime_error("Incomplete sampling fixture");
        cv::Mat source(8, 8, CV_8U);
        for (int y = 0; y < 8; ++y)
            for (int x = 0; x < 8; ++x)
                source.at<unsigned char>(y, x) = x + 8 * y;
        for (int y = 0; y < 8; ++y)
            for (int x = 0; x < 8; ++x)
                if (eis::sample_lanczos4(source, x, y, 128) != source.at<unsigned char>(y, x))
                    throw std::runtime_error("Integer identity mapping differs");
        if (eis::sample_lanczos4(source, -99999, -99999, 128) != 128 ||
            eis::sample_lanczos4(source, std::numeric_limits<float>::quiet_NaN(), 0, 128) != 128)
            throw std::runtime_error("Background handling differs");
        std::cout << "Exact Rust Lanczos4 samples: " << count << "; identity and boundary checks passed\n";
        return 0;
    } catch (const std::exception &e) {
        std::cerr << e.what() << '\n';
        return 1;
    }
}
