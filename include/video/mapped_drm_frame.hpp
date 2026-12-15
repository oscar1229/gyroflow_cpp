// SPDX-License-Identifier: GPL-3.0-or-later
#ifndef MAPPED_DRM_FRAME_HPP
#define MAPPED_DRM_FRAME_HPP

extern "C" {
#include <libavutil/frame.h>
#include <libavutil/hwcontext_drm.h>
}
#include <linux/dma-buf.h>
#include <sys/ioctl.h>
#include <sys/mman.h>
#include <array>
#include <cerrno>
#include <climits>
#include <stdexcept>
#include <system_error>

namespace eis {
// Borrow a CPU-readable view without a plane copy. src must outlive this scope.
class MappedDrmFrame {
    struct Mapping {
        int fd = -1;
        size_t size = 0;
        void *addr = MAP_FAILED;
        bool synced = false;
        int sync(uint64_t flags) const {
            dma_buf_sync access{flags | DMA_BUF_SYNC_READ};
            int rc;
            do { rc = ioctl(fd, DMA_BUF_IOCTL_SYNC, &access); } while (rc < 0 && (errno == EINTR || errno == EAGAIN));
            return rc;
        }
        ~Mapping() {
            if (synced) sync(DMA_BUF_SYNC_END);
            if (addr != MAP_FAILED) munmap(addr, size);
        }
    };
    std::array<Mapping, AV_DRM_MAX_PLANES> maps_{};
    AVFrame view_{};
public:
    MappedDrmFrame(const MappedDrmFrame &) = delete;
    MappedDrmFrame &operator=(const MappedDrmFrame &) = delete;
    explicit MappedDrmFrame(const AVFrame &src) {
        if (src.format != AV_PIX_FMT_DRM_PRIME || !src.data[0] || src.width <= 0 || src.height <= 0)
            throw std::runtime_error("Not a DRM video frame");
        const auto &d = *reinterpret_cast<const AVDRMFrameDescriptor *>(src.data[0]);
        const auto &l = d.layers[0];
        constexpr uint32_t nv12 = MKTAG('N', 'V', '1', '2'), yu12 = MKTAG('Y', 'U', '1', '2');
        if (d.nb_layers != 1 || d.nb_objects < 1 || d.nb_objects > AV_DRM_MAX_PLANES ||
            !((l.format == nv12 && l.nb_planes == 2) || (l.format == yu12 && l.nb_planes == 3)))
            throw std::runtime_error("Unsupported DRM plane layout; use processing.zero_copy=false");
        view_.format = l.format == nv12 ? AV_PIX_FMT_NV12 : AV_PIX_FMT_YUV420P;
        view_.width = src.width;
        view_.height = src.height;
        view_.color_range = src.color_range;
        view_.colorspace = src.colorspace;
        for (int i = 0; i < l.nb_planes; ++i) {
            const auto &p = l.planes[i];
            if (p.object_index < 0 || p.object_index >= d.nb_objects)
                throw std::runtime_error("Invalid DRM object index");
            const auto &o = d.objects[p.object_index];
            const size_t w = i ? ((size_t(src.width) + 1) / 2) * (l.format == nv12 ? 2 : 1) : src.width;
            const size_t h = i ? (size_t(src.height) + 1) / 2 : src.height;
            if (o.format_modifier != 0 || p.offset < 0 || p.pitch <= 0 || p.pitch > INT_MAX ||
                size_t(p.pitch) < w || size_t(p.offset) > o.size || w > o.size - p.offset ||
                h - 1 > (o.size - p.offset - w) / size_t(p.pitch))
                throw std::runtime_error("Cannot map non-linear or invalid DRM planes; use processing.zero_copy=false");
            auto &m = maps_[p.object_index];
            if (m.fd < 0) {
                m.fd = o.fd;
                m.size = o.size;
                m.addr = mmap(nullptr, m.size, PROT_READ, MAP_SHARED, m.fd, 0);
                if (m.addr == MAP_FAILED || m.sync(DMA_BUF_SYNC_START) < 0)
                    throw std::system_error(errno, std::generic_category(), "Read DMA-BUF");
                m.synced = true;
            }
            view_.data[i] = static_cast<uint8_t *>(m.addr) + p.offset;
            view_.linesize[i] = int(p.pitch);
        }
    }
    const AVFrame &view() const { return view_; }
};
} // namespace eis

#endif  // MAPPED_DRM_FRAME_HPP
