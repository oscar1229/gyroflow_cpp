// SPDX-License-Identifier: GPL-3.0-or-later
// Sampling order and u8 conversion match Gyroflow CPU Luma8.
#include "sampling/lanczos4.hpp"
#include <algorithm>
#include <cmath>

namespace eis {

namespace {

constexpr float lanczos4_coefficients[32][8] = {
    {0.000000f, 0.000000f, 0.000000f, 1.000000f, 0.000000f, 0.000000f, 0.000000f, 0.000000f},
    {-0.002981f, 0.009625f, -0.027053f, 0.998265f, 0.029187f, -0.010246f, 0.003264f, -0.000062f},
    {-0.005661f, 0.018562f, -0.051889f, 0.993077f, 0.060407f, -0.021035f, 0.006789f, -0.000250f},
    {-0.008027f, 0.026758f, -0.074449f, 0.984478f, 0.093543f, -0.032281f, 0.010545f, -0.000567f},
    {-0.010071f, 0.034167f, -0.094690f, 0.972534f, 0.128459f, -0.043886f, 0.014499f, -0.001012f},
    {-0.011792f, 0.040757f, -0.112589f, 0.957333f, 0.165004f, -0.055744f, 0.018613f, -0.001582f},
    {-0.013191f, 0.046507f, -0.128145f, 0.938985f, 0.203012f, -0.067742f, 0.022845f, -0.002271f},
    {-0.014275f, 0.051405f, -0.141372f, 0.917621f, 0.242303f, -0.079757f, 0.027146f, -0.003071f},
    {-0.015054f, 0.055449f, -0.152304f, 0.893389f, 0.282684f, -0.091661f, 0.031468f, -0.003971f},
    {-0.015544f, 0.058648f, -0.160990f, 0.866453f, 0.323952f, -0.103318f, 0.035754f, -0.004956f},
    {-0.015761f, 0.061020f, -0.167496f, 0.836995f, 0.365895f, -0.114591f, 0.039949f, -0.006011f},
    {-0.015727f, 0.062590f, -0.171900f, 0.805208f, 0.408290f, -0.125335f, 0.043992f, -0.007117f},
    {-0.015463f, 0.063390f, -0.174295f, 0.771299f, 0.450908f, -0.135406f, 0.047823f, -0.008254f},
    {-0.014995f, 0.063460f, -0.174786f, 0.735484f, 0.493515f, -0.144657f, 0.051378f, -0.009399f},
    {-0.014349f, 0.062844f, -0.173485f, 0.697987f, 0.535873f, -0.152938f, 0.054595f, -0.010527f},
    {-0.013551f, 0.061594f, -0.170517f, 0.659039f, 0.577742f, -0.160105f, 0.057411f, -0.011613f},
    {-0.012630f, 0.059764f, -0.166011f, 0.618877f, 0.618877f, -0.166011f, 0.059764f, -0.012630f},
    {-0.011613f, 0.057411f, -0.160105f, 0.577742f, 0.659039f, -0.170517f, 0.061594f, -0.013551f},
    {-0.010527f, 0.054595f, -0.152938f, 0.535873f, 0.697987f, -0.173485f, 0.062844f, -0.014349f},
    {-0.009399f, 0.051378f, -0.144657f, 0.493515f, 0.735484f, -0.174786f, 0.063460f, -0.014995f},
    {-0.008254f, 0.047823f, -0.135406f, 0.450908f, 0.771299f, -0.174295f, 0.063390f, -0.015463f},
    {-0.007117f, 0.043992f, -0.125336f, 0.408290f, 0.805208f, -0.171900f, 0.062590f, -0.015727f},
    {-0.006011f, 0.039949f, -0.114591f, 0.365895f, 0.836995f, -0.167496f, 0.061020f, -0.015761f},
    {-0.004956f, 0.035754f, -0.103318f, 0.323952f, 0.866453f, -0.160990f, 0.058648f, -0.015544f},
    {-0.003971f, 0.031468f, -0.091661f, 0.282684f, 0.893389f, -0.152304f, 0.055449f, -0.015054f},
    {-0.003071f, 0.027146f, -0.079757f, 0.242303f, 0.917621f, -0.141372f, 0.051405f, -0.014275f},
    {-0.002271f, 0.022845f, -0.067742f, 0.203012f, 0.938985f, -0.128145f, 0.046507f, -0.013191f},
    {-0.001582f, 0.018613f, -0.055744f, 0.165004f, 0.957333f, -0.112589f, 0.040757f, -0.011792f},
    {-0.001012f, 0.014499f, -0.043886f, 0.128459f, 0.972534f, -0.094690f, 0.034167f, -0.010071f},
    {-0.000567f, 0.010545f, -0.032281f, 0.093543f, 0.984478f, -0.074449f, 0.026758f, -0.008027f},
    {-0.000250f, 0.006789f, -0.021035f, 0.060407f, 0.993077f, -0.051889f, 0.018562f, -0.005661f},
    {-0.000062f, 0.003264f, -0.010246f, 0.029187f, 0.998265f, -0.027053f, 0.009625f, -0.002981f},
};

} // namespace

unsigned char sample_lanczos4(const cv::Mat &source, float x, float y, unsigned char background) {
    // Rust f32::round rounds halfway away from zero; the phase uses the low five bits.
    if (!std::isfinite(x) || !std::isfinite(y) || std::abs(x) > 1e6f || std::abs(y) > 1e6f)
        return background;

    int ix = static_cast<int>(std::round((x - 3.0f) * 32.0f));
    int iy = static_cast<int>(std::round((y - 3.0f) * 32.0f));
    int sx = static_cast<int>(std::floor(ix / 32.0)), sy = static_cast<int>(std::floor(iy / 32.0));
    const float *cx = lanczos4_coefficients[static_cast<unsigned>(ix) & 31];
    const float *cy = lanczos4_coefficients[static_cast<unsigned>(iy) & 31];

    float total = 0;
    for (int yy = 0; yy < 8; ++yy) {
        if (sy + yy < 0 || sy + yy >= source.rows) {
            total += background * cy[yy];
            continue;
        }
        const auto *row = source.ptr<unsigned char>(sy + yy);
        float sum = 0;
        for (int xx = 0; xx < 8; ++xx) {
            float pixel = (sx + xx >= 0 && sx + xx < source.cols) ? row[sx + xx] : background;
            sum += pixel * cx[xx];
        }
        total += sum * cy[yy];
    }

    // Rust's float-to-u8 cast saturates and truncates; OpenCV remap rounds instead.
    return static_cast<unsigned char>(std::clamp(total, 0.0f, 255.0f));
}

void remap_lanczos4(const cv::Mat &source, cv::Mat &target, const cv::Mat &x, const cv::Mat &y,
                    unsigned char background) {
    CV_Assert(source.type() == CV_8UC1 && target.type() == CV_8UC1);
    CV_Assert(x.type() == CV_32FC1 && y.type() == CV_32FC1 && x.size() == y.size() &&
                x.size() == target.size());

    cv::parallel_for_(cv::Range(0, target.rows), [&](const cv::Range &rows) {
        for (int row = rows.start; row < rows.end; ++row) {
            auto *output = target.ptr<unsigned char>(row);
            const auto *mx = x.ptr<float>(row);
            const auto *my = y.ptr<float>(row);
            for (int col = 0; col < target.cols; ++col)
                output[col] = sample_lanczos4(source, mx[col], my[col], background);
        }
    });
}

} // namespace eis
