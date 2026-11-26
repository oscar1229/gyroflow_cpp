// SPDX-License-Identifier: GPL-3.0-or-later
#include "video/video.hpp"
#include "mapping/gyroflow_map.hpp"
#include "mapping/rolling_shutter.hpp"
#include "motion/optical_correction.hpp"
#include "pipeline/online_stabilizer.hpp"
#include "sampling/lanczos4.hpp"
#include "synchronization/time_offset.hpp"
#include "video/encoding.hpp"
extern "C" {
#include <libavcodec/avcodec.h>
#include <libavformat/avformat.h>
}
#include <algorithm>
#include <chrono>
#include <cmath>
#include <iostream>
#include <optional>
#include <stdexcept>

namespace eis {
namespace {
void checked(int code, const char *action) {
    if (code < 0) {
        char e[AV_ERROR_MAX_STRING_SIZE];
        av_strerror(code, e, sizeof(e));
        throw std::runtime_error(std::string(action) + ": " + e);
    }
}

struct Resources {
    AVFormatContext *input = nullptr, *output = nullptr;
    AVCodecContext *decoder = nullptr, *encoder = nullptr;
    AVFrame *source = av_frame_alloc(), *target = av_frame_alloc();
    AVPacket *packet = av_packet_alloc(), *encoded = av_packet_alloc();
    std::filesystem::path temporary;

    ~Resources() {
        av_packet_free(&packet);
        av_packet_free(&encoded);
        av_frame_free(&source);
        av_frame_free(&target);
        avcodec_free_context(&decoder);
        avcodec_free_context(&encoder);
        avformat_close_input(&input);
        if (output) {
            if (output->pb)
                avio_closep(&output->pb);
            avformat_free_context(output);
        }
        if (!temporary.empty()) {
            std::error_code ignored;
            std::filesystem::remove(temporary, ignored);
        }
    }
};
} // namespace

int render_yuv(const RunConfig &run) {
    const auto &c = run.processing;
    const auto &output = run.output_video;
    const int limit = run.frame_limit;
    ImuJsonReader imu(run.imu_json);
    OnlineStabilizer online(c);
    OpticalCorrection optical(c);

    Resources r;
    if (!r.source || !r.target || !r.packet || !r.encoded)
        throw std::bad_alloc();

    checked(avformat_open_input(&r.input, run.input_video.c_str(), nullptr, nullptr), "Open video");
    checked(avformat_find_stream_info(r.input, nullptr), "Read video streams");
    int index = av_find_best_stream(r.input, AVMEDIA_TYPE_VIDEO, -1, -1, nullptr, 0);
    checked(index, "Find video");
    auto stream = r.input->streams[index];
    auto rate = av_guess_frame_rate(r.input, stream, nullptr);
    double fps = av_q2d(rate);
    if (!std::isfinite(fps) || fps <= 0 || fps > 240 || std::abs(fps - c.fps) > c.fps * 0.0011 ||
        stream->codecpar->width != c.input_width || stream->codecpar->height != c.input_height)
        throw std::runtime_error("Video size/FPS differs from calibration config");
    if (c.readout_ms > 1000 / fps)
        throw std::runtime_error("Readout exceeds a frame period");

    const AVCodec *decoder = avcodec_find_decoder(stream->codecpar->codec_id);
    if (!decoder)
        throw std::runtime_error("No decoder");
    r.decoder = avcodec_alloc_context3(decoder);
    if (!r.decoder)
        throw std::bad_alloc();
    checked(avcodec_parameters_to_context(r.decoder, stream->codecpar), "Decoder parameters");
    r.decoder->thread_count = 1;
    checked(avcodec_open2(r.decoder, decoder, nullptr), "Open decoder");
    if (r.decoder->pix_fmt != AV_PIX_FMT_YUV420P && r.decoder->pix_fmt != AV_PIX_FMT_YUVJ420P)
        throw std::runtime_error("Video input must be 8-bit YUV420");

    std::filesystem::create_directories(output.parent_path());
    auto stamp = std::chrono::steady_clock::now().time_since_epoch().count();
    auto temporary =
        output.parent_path() / (output.stem().string() + ".partial-" + std::to_string(stamp) + ".mp4");
    if (std::filesystem::exists(temporary))
        throw std::runtime_error("Temporary path exists");
    r.temporary = temporary;

    checked(avformat_alloc_output_context2(&r.output, nullptr, "mp4", temporary.c_str()), "Create MP4");
    const AVCodec *encoder = avcodec_find_encoder_by_name("libx264");
    if (!encoder)
        throw std::runtime_error("FFmpeg libx264 encoder is required");
    r.encoder = avcodec_alloc_context3(encoder);
    if (!r.encoder)
        throw std::bad_alloc();
    open_h264_encoder(r.encoder, r.decoder, rate, c.output_width, c.output_height, c.bitrate_mbps,
                      r.output->oformat->flags & AVFMT_GLOBALHEADER);

    AVStream *out = avformat_new_stream(r.output, nullptr);
    if (!out)
        throw std::bad_alloc();
    out->time_base = r.encoder->time_base;
    out->avg_frame_rate = rate;
    checked(avcodec_parameters_from_context(out->codecpar, r.encoder), "Encoder parameters");
    checked(avio_open(&r.output->pb, temporary.c_str(), AVIO_FLAG_WRITE), "Open output");
    checked(avformat_write_header(r.output, nullptr), "Write MP4 header");

    r.target->width = c.output_width;
    r.target->height = c.output_height;
    r.target->format = r.encoder->pix_fmt;
    r.target->color_range = r.encoder->color_range;
    r.target->colorspace = r.encoder->colorspace;
    r.target->color_primaries = r.encoder->color_primaries;
    r.target->color_trc = r.encoder->color_trc;
    checked(av_frame_get_buffer(r.target, 32), "Allocate output frame");

    auto drain = [&]() {
        int code;
        while ((code = avcodec_receive_packet(r.encoder, r.encoded)) >= 0) {
            if (r.encoded->duration <= 0)
                r.encoded->duration = 1;
            av_packet_rescale_ts(r.encoded, r.encoder->time_base, out->time_base);
            r.encoded->stream_index = out->index;
            checked(av_interleaved_write_frame(r.output, r.encoded), "Write encoded frame");
            av_packet_unref(r.encoded);
        }
        if (code != AVERROR(EAGAIN) && code != AVERROR_EOF)
            checked(code, "Read encoder packet");
    };

    int frames = 0, held = 0, optical_applied = 0;
    size_t invalid = 0, pixels = 0;
    const double timebase_ms = av_q2d(stream->time_base) * 1000;
    const double timestamp_tolerance = std::max(0.01, timebase_ms / 2 + 1e-6);
    const int64_t start_time = stream->start_time == AV_NOPTS_VALUE ? 0 : stream->start_time;
    cv::Mat mx, my;

    auto process = [&]() {
        checked(av_frame_make_writable(r.target), "Prepare output buffer");
        if (r.source->best_effort_timestamp == AV_NOPTS_VALUE)
            throw std::runtime_error("Online synchronization requires decoded frame timestamps");
        const double t = (double(r.source->best_effort_timestamp) - double(start_time)) * timebase_ms;
        if (std::abs(t - frames * 1000.0 / fps) > timestamp_tolerance)
            throw std::runtime_error("Unexpected frame timestamps: CFR input required");

        auto target_rotation = online.prepare_frame(t, imu);
        const auto &poses = online.poses();
        if (c.optical_correction) {
            const double center = motion_time(c, t);
            std::optional<Eigen::Quaterniond> imu_pose;
            if (!poses.empty() && center >= poses.front().time_ms && center <= poses.back().time_ms)
                imu_pose = at_video(poses, c, t);

            const cv::Mat luma(c.input_height, c.input_width, CV_8U, r.source->data[0], r.source->linesize[0]);
            if (auto corrected = optical.update(luma, imu_pose, target_rotation)) {
                target_rotation = *corrected;
                ++optical_applied;
            }
        }

        make_gyroflow_map(c, poses, t, target_rotation, mx, my);
        if (poses.empty() || motion_time(c, t - c.readout_ms / 2) < poses.front().time_ms ||
            motion_time(c, t + c.readout_ms / 2) > poses.back().time_ms)
            ++held;

        for (int plane = 0; plane < 3; ++plane) {
            int div = plane ? 2 : 1;
            cv::Mat source(c.input_height / div, c.input_width / div, CV_8U, r.source->data[plane],
                           r.source->linesize[plane]);
            cv::Mat target(c.output_height / div, c.output_width / div, CV_8U, r.target->data[plane],
                           r.target->linesize[plane]);
            cv::Mat x, y;
            if (plane) {
                x.create(c.output_height / 2, c.output_width / 2, CV_32F);
                y.create(x.size(), CV_32F);
                for (int row = 0; row < x.rows; ++row)
                    for (int col = 0; col < x.cols; ++col) {
                        x.at<float>(row, col) = mx.at<float>(row * 2, col * 2) / 2;
                        y.at<float>(row, col) = my.at<float>(row * 2, col * 2) / 2;
                    }
            } else {
                x = mx;
                y = my;
            }

            remap_lanczos4(source, target, x, y, plane ? 128 : 0);
        }

        invalid +=
            cv::countNonZero((mx < 0) | (my < 0) | (mx >= c.input_width - 1) | (my >= c.input_height - 1));
        pixels += mx.total();

        r.target->pts = frames;
        checked(avcodec_send_frame(r.encoder, r.target), "Send output frame");
        drain();
        if (++frames % 30 == 0) {
            std::cerr << "Frames: " << frames;
            if (limit)
                std::cerr << '/' << limit;
            std::cerr << '\n';
        }
    };

    std::cerr << "C++: online VQF -> bounded lookahead SLERP -> fixed crop -> Lanczos4 -> H.264\n";
    std::cerr << "FFmpeg: " << av_version_info() << ", avcodec " << avcodec_version()
              << ", GOP=" << r.encoder->gop_size << "\n";

    bool eof = false;
    while (!limit || frames < limit) {
        int code = avcodec_receive_frame(r.decoder, r.source);
        if (code >= 0) {
            process();
            av_frame_unref(r.source);
            continue;
        }
        if (code == AVERROR_EOF)
            break;
        if (code != AVERROR(EAGAIN))
            checked(code, "Decode frame");
        if (eof)
            throw std::runtime_error("Decoder stalled at EOF");
        bool found = false;
        while (!found) {
            code = av_read_frame(r.input, r.packet);
            if (code == AVERROR_EOF) {
                eof = true;
                checked(avcodec_send_packet(r.decoder, nullptr), "Flush decoder");
                break;
            }
            checked(code, "Read packet");
            if (r.packet->stream_index == index) {
                checked(avcodec_send_packet(r.decoder, r.packet), "Send video packet");
                found = true;
            }
            av_packet_unref(r.packet);
        }
    }

    if (!frames || (limit && frames != limit))
        throw std::runtime_error("Video ended before expected frame count");
    checked(avcodec_send_frame(r.encoder, nullptr), "Flush encoder");
    drain();
    checked(av_write_trailer(r.output), "Finalize MP4");
    checked(avio_closep(&r.output->pb), "Close output");

    std::filesystem::create_hard_link(temporary, output);
    std::filesystem::remove(temporary);
    r.temporary.clear();

    std::cerr << "Saved " << output << ": " << frames << " frames, out-of-image pixels "
              << 100.0 * invalid / pixels << "%\n";
    if (held)
        std::cerr << "WARNING: " << held << " frames overlap missing IMU coverage; endpoints held.\n";
    if (c.optical_correction)
        std::cerr << "Optical correction: " << optical_applied << " frames corrected, "
                  << frames - optical_applied << " frames used IMU only.\n";
    std::cerr << "Video only; audio omitted.\n";
    return 0;
}
} // namespace eis
