// SPDX-License-Identifier: GPL-3.0-or-later
#include "video/encoding.hpp"
extern "C" {
#include <libavutil/opt.h>
}
#include <algorithm>
#include <stdexcept>

namespace eis {
void open_h264_encoder(AVCodecContext *encoder, const AVCodecContext *source, AVRational rate, int width,
                        int height, double bitrate_mbps, bool global_header) {
    encoder->width = width;
    encoder->height = height;
    encoder->time_base = av_inv_q(rate);
    encoder->framerate = rate;
    encoder->pix_fmt = source->pix_fmt;

    encoder->color_range = source->color_range;
    encoder->colorspace = source->colorspace;
    encoder->color_primaries = source->color_primaries;
    encoder->color_trc = source->color_trc;
    encoder->sample_aspect_ratio = source->sample_aspect_ratio;

    encoder->gop_size = std::max(1, int(av_q2d(rate)));
    encoder->thread_count = 0;
    encoder->max_b_frames = 0;

    encoder->bit_rate = static_cast<int64_t>(bitrate_mbps * 1024 * 1024);

    if (global_header)
        encoder->flags |= AV_CODEC_FLAG_GLOBAL_HEADER;
    if (av_opt_set(encoder->priv_data, "tune", "zerolatency", 0) < 0)
        throw std::runtime_error("Cannot configure x264 for low latency");

    int code = avcodec_open2(encoder, encoder->codec, nullptr);
    if (code < 0) {
        char error[AV_ERROR_MAX_STRING_SIZE];
        av_strerror(code, error, sizeof(error));
        throw std::runtime_error(std::string("Open H.264 encoder: ") + error);
    }
}
} // namespace eis
