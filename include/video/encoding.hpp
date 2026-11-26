// SPDX-License-Identifier: GPL-3.0-or-later
#pragma once
extern "C" {
#include <libavcodec/avcodec.h>
}

namespace eis {
void open_h264_encoder(AVCodecContext *encoder, const AVCodecContext *source, AVRational rate, int width,
                       int height, double bitrate_mbps, bool global_header);
}
