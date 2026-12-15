// SPDX-License-Identifier: GPL-3.0-or-later
#include "video/video.hpp"
#include "mapping/gyroflow_map.hpp"
#include "mapping/adaptive_zoom.hpp"
#include "mapping/rolling_shutter.hpp"
#include "motion/optical_correction.hpp"
#include "pipeline/online_stabilizer.hpp"
#include "sampling/lanczos4.hpp"
#include "synchronization/time_offset.hpp"
#include "video/encoding.hpp"
#ifdef EIS_VULKAN_DISPLAY
#include "video/vulkan_display.hpp"
#ifdef __linux__
#include "video/mapped_drm_frame.hpp"
#endif
#endif
extern "C" {
#include <libavcodec/avcodec.h>
#include <libavformat/avformat.h>
}
#include <algorithm>
#include <chrono>
#include <cmath>
#include <iomanip>
#include <iostream>
#include <sstream>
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
    AVFormatContext *input = nullptr;
    AVCodecContext *decoder = nullptr;
    AVFrame *source = av_frame_alloc();
    AVPacket *packet = av_packet_alloc();

    ~Resources() {
        av_packet_free(&packet);
        av_frame_free(&source);
        avcodec_free_context(&decoder);
        avformat_close_input(&input);
    }
};

struct VideoWriter {
    AVFormatContext *output = nullptr;
    AVCodecContext *encoder = nullptr;
    AVFrame *frame = av_frame_alloc();
    AVPacket *encoded = av_packet_alloc();
    AVStream *out = nullptr;
    std::filesystem::path temporary;
    cv::Mat mx, my;
    size_t invalid = 0, pixels = 0;

    ~VideoWriter() {
        av_packet_free(&encoded);
        av_frame_free(&frame);
        avcodec_free_context(&encoder);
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

    void open(const std::filesystem::path &path, const Config &c, AVCodecContext *decoder, AVRational rate) {
        if (!frame || !encoded)
            throw std::bad_alloc();
        std::filesystem::create_directories(path.parent_path());
        auto stamp = std::chrono::steady_clock::now().time_since_epoch().count();
        const auto candidate =
            path.parent_path() / (path.stem().string() + ".partial-" + std::to_string(stamp) + ".mp4");
        if (std::filesystem::exists(candidate))
            throw std::runtime_error("Temporary path exists");
        temporary = candidate;

        checked(avformat_alloc_output_context2(&output, nullptr, "mp4", temporary.c_str()), "Create MP4");
        const AVCodec *codec = avcodec_find_encoder_by_name("libx264");
        if (!codec)
            throw std::runtime_error("FFmpeg libx264 encoder is required");
        encoder = avcodec_alloc_context3(codec);
        if (!encoder)
            throw std::bad_alloc();
        open_h264_encoder(encoder, decoder, rate, c.output_width, c.output_height, c.bitrate_mbps,
                            output->oformat->flags & AVFMT_GLOBALHEADER);

        out = avformat_new_stream(output, nullptr);
        if (!out)
            throw std::bad_alloc();
        out->time_base = encoder->time_base;
        out->avg_frame_rate = rate;
        checked(avcodec_parameters_from_context(out->codecpar, encoder), "Encoder parameters");
        checked(avio_open(&output->pb, temporary.c_str(), AVIO_FLAG_WRITE), "Open output");
        checked(avformat_write_header(output, nullptr), "Write MP4 header");

        frame->width = c.output_width;
        frame->height = c.output_height;
        frame->format = encoder->pix_fmt;
        frame->color_range = encoder->color_range;
        frame->colorspace = encoder->colorspace;
        frame->color_primaries = encoder->color_primaries;
        frame->color_trc = encoder->color_trc;
        checked(av_frame_get_buffer(frame, 32), "Allocate output frame");
        std::cerr << "H.264 (Lanczos4), FFmpeg " << av_version_info() << ", GOP=" << encoder->gop_size << '\n';
    }

    void drain(StageTimes *times) {
        int code;
        while ((code = timed(times, Stage::EncodeReceive, [&] { return avcodec_receive_packet(encoder, encoded); })) >= 0) {
            if (encoded->duration <= 0)
                encoded->duration = 1;
            av_packet_rescale_ts(encoded, encoder->time_base, out->time_base);
            encoded->stream_index = out->index;
            checked(timed(times, Stage::Mux, [&] { return av_interleaved_write_frame(output, encoded); }), "Write encoded frame");
            av_packet_unref(encoded);
        }
        if (code != AVERROR(EAGAIN) && code != AVERROR_EOF)
            checked(code, "Read encoder packet");
    }

    void write(const Config &c, const AVFrame &input, const std::vector<Eigen::Matrix3d> &rows,
                double fov, int index, StageTimes *times) {
        checked(av_frame_make_writable(frame), "Prepare output buffer");
        {
            StageTimer timer(times, Stage::Map);
            make_gyroflow_map(c, rows, fov, mx, my);
        }
        for (int plane = 0; plane < 3; ++plane) {
            StageTimer timer(times, Stage::Sampling);
            int div = plane ? 2 : 1;
            cv::Mat source(c.input_height / div, c.input_width / div, CV_8U, input.data[plane],
                            input.linesize[plane]);
            cv::Mat target(c.output_height / div, c.output_width / div, CV_8U, frame->data[plane],
                            frame->linesize[plane]);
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

        frame->pts = index;
        checked(timed(times, Stage::EncodeSend, [&] { return avcodec_send_frame(encoder, frame); }), "Send output frame");
        drain(times);
    }

    void finish(const std::filesystem::path &path, int frames, StageTimes *times) {
        checked(timed(times, Stage::EncodeSend, [&] { return avcodec_send_frame(encoder, nullptr); }), "Flush encoder");
        drain(times);
        StageTimer finalize(times, Stage::Finalize);
        checked(av_write_trailer(output), "Finalize MP4");
        checked(avio_closep(&output->pb), "Close output");

        std::filesystem::create_hard_link(temporary, path);
        std::filesystem::remove(temporary);
        temporary.clear();

        std::cerr << "Saved " << path << ": " << frames << " frames, out-of-image pixels "
                    << 100.0 * invalid / pixels << "%\n";
    }
};
} // namespace

RunResult render_yuv(const RunConfig &run) {
    const auto &c = run.processing;
    const auto &output = run.output_video;
    const int limit = run.frame_limit;
    ImuJsonReader imu(run.imu_json);
    OnlineStabilizer online(c);
    AdaptiveZoom crop(c);
    OpticalCorrection optical(c);

    Resources r;
    if (!r.source || !r.packet)
        throw std::bad_alloc();

    checked(avformat_open_input(&r.input, run.input_video.c_str(), nullptr, nullptr), "Open video");
    checked(avformat_find_stream_info(r.input, nullptr), "Read video streams");
    int index = av_find_best_stream(r.input, AVMEDIA_TYPE_VIDEO, -1, -1, nullptr, 0); // 选出一帧，读取帧率,分辨率
    checked(index, "Find video");
    auto stream = r.input->streams[index];
    auto rate = av_guess_frame_rate(r.input, stream, nullptr);
    double fps = av_q2d(rate);
    if (!std::isfinite(fps) || fps <= 0 || fps > 240 || std::abs(fps - c.fps) > c.fps * 0.0011 ||
        stream->codecpar->width != c.input_width || stream->codecpar->height != c.input_height)
        throw std::runtime_error("Video size/FPS differs from calibration config");
    if (c.readout_ms > 1000 / fps)
        throw std::runtime_error("Readout exceeds a frame period");

    // 配置解码器
    const AVCodec *decoder = avcodec_find_decoder(stream->codecpar->codec_id);
    if (!decoder)
        throw std::runtime_error("No decoder");
    const AVCodec *hw = nullptr;
    if (run.hardware_decode && run.render_mode == RenderMode::Display &&
        stream->codecpar->codec_id == AV_CODEC_ID_H264)
        hw = avcodec_find_decoder_by_name("h264_stcodec");
    bool use_drm = false;
#ifdef EIS_VULKAN_DISPLAY
    std::optional<VulkanDisplay> display;
    if (run.render_mode == RenderMode::Display) {
        display.emplace(c, run.profile_stabilization);
#ifdef __linux__
        use_drm = hw && run.zero_copy && display->supports_dma_buf();
#endif
    }
#else
    if (run.render_mode == RenderMode::Display)
        throw std::runtime_error("Display requires a build with -DEIS_VULKAN_DISPLAY=ON");
#endif
    auto open_decoder = [&](const AVCodec *codec) {
        r.decoder = avcodec_alloc_context3(codec);
        if (!r.decoder)
            throw std::bad_alloc();
        checked(avcodec_parameters_to_context(r.decoder, stream->codecpar), "Decoder parameters");
        r.decoder->pkt_timebase = stream->time_base;
        r.decoder->thread_count = 1;
        if (codec == hw) {
            r.decoder->opaque = &use_drm;
            r.decoder->get_format = [](AVCodecContext *ctx, const AVPixelFormat *formats) {
                if (*static_cast<const bool *>(ctx->opaque))
                    for (auto p = formats; *p != AV_PIX_FMT_NONE; ++p)
                        if (*p == AV_PIX_FMT_DRM_PRIME) return *p;
                for (; *formats != AV_PIX_FMT_NONE; ++formats)
                    if (*formats == AV_PIX_FMT_NV12 || *formats == AV_PIX_FMT_YUV420P)
                        return *formats;
                return AV_PIX_FMT_NONE;
            };
        }
        return avcodec_open2(r.decoder, codec, nullptr);
    };
    if (!hw || open_decoder(hw) < 0) {
        if (hw)
            std::cerr << "Cannot open h264_stcodec; falling back to software decoding\n";
        avcodec_free_context(&r.decoder);
        checked(open_decoder(decoder), "Open decoder");
    }
    std::cerr << "Decoder: " << r.decoder->codec->name << '\n';

    std::optional<VideoWriter> writer;
    if (run.render_mode == RenderMode::Video)
        writer.emplace().open(output, c, r.decoder, rate);

    // 性能统计
    int frames = 0, held = 0, optical_applied = 0; // held: 无imu数据的帧
    bool closed = false;
    StageTimes totals;
    auto *loop_times = run.profile_stabilization ? &totals : nullptr;
    int gpu_timed_frames = 0;
    const double timebase_ms = av_q2d(stream->time_base) * 1000; // 一个时间戳等于多少ms
    const double timestamp_tolerance = std::max(0.01, timebase_ms / 2 + 1e-6);
    const int64_t start_time = stream->start_time == AV_NOPTS_VALUE ? 0 : stream->start_time;
    auto process = [&]() {
        // 将时间戳换算为视频流起点的毫秒数
        if (r.source->best_effort_timestamp == AV_NOPTS_VALUE)
            throw std::runtime_error("Online synchronization requires decoded frame timestamps");
        const double t = (double(r.source->best_effort_timestamp) - double(start_time)) * timebase_ms;
        if (std::abs(t - frames * 1000.0 / fps) > timestamp_tolerance)
            throw std::runtime_error("Unexpected frame timestamps: CFR input required");

        if (r.source->width != c.input_width || r.source->height != c.input_height)
            throw std::runtime_error("Decoded frame size differs from calibration");
        if (r.source->format != AV_PIX_FMT_YUV420P && r.source->format != AV_PIX_FMT_YUVJ420P &&
            !(run.render_mode == RenderMode::Display && (r.source->format == AV_PIX_FMT_NV12 ||
                                                        (use_drm && r.source->format == AV_PIX_FMT_DRM_PRIME))))
            throw std::runtime_error("Unsupported decoded pixel format " + std::to_string(r.source->format));
        StageTimes frame_times;
        auto *times = run.profile_stabilization ? &frame_times : nullptr; // 计时
        auto target_rotation = online.prepare_frame(t, imu, times); // 得到t时刻期望的朝向
        const auto &poses = online.poses(); // 实际相机姿态
        // 光学校正，默认false
        if (c.optical_correction) {
            StageTimer timer(times, Stage::Optical);
            const double center = motion_time(c, t);
            std::optional<Eigen::Quaterniond> imu_pose;
            if (!poses.empty() && center >= poses.front().time_ms && center <= poses.back().time_ms)
                imu_pose = at_video(poses, c, t);

            const AVFrame *cpu = r.source;
#if defined(EIS_VULKAN_DISPLAY) && defined(__linux__)
            std::optional<MappedDrmFrame> mapped;
            if (cpu->format == AV_PIX_FMT_DRM_PRIME)
                cpu = &mapped.emplace(*cpu).view();
#endif
            const cv::Mat luma(c.input_height, c.input_width, CV_8U, cpu->data[0], cpu->linesize[0]);
            if (auto corrected = optical.update(luma, imu_pose, target_rotation)) {
                target_rotation = *corrected;
                ++optical_applied;
            }
        }

        // 无imu数据覆盖到的帧
        if (poses.empty() || motion_time(c, t - c.readout_ms / 2) < poses.front().time_ms ||
            motion_time(c, t + c.readout_ms / 2) > poses.back().time_ms)
            ++held;

        std::vector<Eigen::Matrix3d> rows;
        double fov;
        {
            StageTimer timer(times, Stage::Rows);
            rows = rolling_shutter_matrices(c, poses, t, target_rotation); // 快门校正，计算每行旋转矩阵
            fov = crop.update_with_pose(rows, t, target_rotation, poses);
        }
        if (writer) {
            writer->write(c, *r.source, rows, fov, frames, times);
        }
#ifdef EIS_VULKAN_DISPLAY
        else {
            RemapTiming timing;
            // 显示
            if (!display->present(*r.source, rows, fov, t, timing, loop_times)) {
                closed = true;
                return;
            }
            if (timing.device_ms) {
                ++gpu_timed_frames;
                frame_times[Stage::GpuRemap] = *timing.device_ms;
            }
        }
#endif
        if (times)
            totals.add(frame_times);
        ++frames;
    };

    // 主循环
    const auto loop_start = std::chrono::steady_clock::now();
    auto previous_completion = loop_start;
    auto window_start = loop_start;
    constexpr int progress_interval = 30;
    std::vector<double> intervals;
    bool eof = false;
    while (!closed && (!limit || frames < limit)) {
#ifdef EIS_VULKAN_DISPLAY
        if (display && !display->is_open()) {
            closed = true;
            break;
        }
#endif
        int code = timed(loop_times, Stage::DecodeReceive, [&] { return avcodec_receive_frame(r.decoder, r.source); }); // 包括解码器缓存全部读完
        if (code >= 0) { // 正常读取
            process();
            av_frame_unref(r.source);
            if (!closed && (loop_times || frames % progress_interval == 0)) {
                const auto now = std::chrono::steady_clock::now();
                if (loop_times) {
                    intervals.push_back(std::chrono::duration<double, std::milli>(now - previous_completion).count());
                    previous_completion = now;
                }
                if (frames % progress_interval == 0) {
                    const double seconds = std::chrono::duration<double>(now - window_start).count();
                    window_start = now;
                    std::ostringstream line;
                    line << "Frames: " << frames;
                    if (limit)
                        line << '/' << limit;
                    line << ", FPS: " << std::fixed << std::setprecision(2) << progress_interval / seconds;
                    std::cerr << line.str() << '\n';
                }
            }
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
            code = timed(loop_times, Stage::Demux, [&] { return av_read_frame(r.input, r.packet); });
            if (code == AVERROR_EOF) {
                eof = true;
                checked(timed(loop_times, Stage::DecodeSend, [&] { return avcodec_send_packet(r.decoder, nullptr); }), "Flush decoder");
                break;
            }
            checked(code, "Read packet");
            if (r.packet->stream_index == index) { // 目标视频流
                checked(timed(loop_times, Stage::DecodeSend, [&] { return avcodec_send_packet(r.decoder, r.packet); }), "Send video packet");
                found = true;
            }
            av_packet_unref(r.packet);
        }
    }

    if (!closed && (!frames || (limit && frames != limit)))
        throw std::runtime_error("Video ended before expected frame count");
    if (writer)
        writer->finish(output, frames, loop_times);
    else
        std::cerr << "Displayed " << frames << " frames\n";
    const auto loop_end = std::chrono::steady_clock::now();
    const double wall_seconds = std::chrono::duration<double>(loop_end - loop_start).count();
    if (!intervals.empty()) {
        auto p95 = intervals.begin() + static_cast<size_t>(std::ceil(0.95 * intervals.size())) - 1;
        std::nth_element(intervals.begin(), p95, intervals.end());
        std::cerr << "Frame completion interval P95 (without final drain): " << *p95 << " ms\n";
    }
    if (held)
        std::cerr << "WARNING: " << held << " frames overlap missing IMU coverage; endpoints held.\n";
    if (c.optical_correction)
        std::cerr << "Optical correction: " << optical_applied << " frames corrected, "
                    << frames - optical_applied << " frames used IMU only.\n";
    std::cerr << "Video only; audio omitted.\n";
    if (run.profile_stabilization)
        totals.report(std::cerr, frames, c.optical_correction, run.render_mode == RenderMode::Display,
                        gpu_timed_frames, wall_seconds * 1000);
    return {frames, loop_start, loop_end};
}
} // namespace eis
