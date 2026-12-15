// SPDX-License-Identifier: GPL-3.0-or-later
#ifndef VULKAN_DISPLAY_HPP
#define VULKAN_DISPLAY_HPP

#include "input/config.hpp"
#include <memory>
#include <optional>

struct AVFrame;

namespace eis {

struct StageTimes;

struct RemapTiming {
    double fence_ms = 0; // Isolated warp submission, measured by the host.
    std::optional<double> device_ms;
};

class VulkanDisplay {
public:
    explicit VulkanDisplay(const Config &config, bool profile = false);
    ~VulkanDisplay();

    // Device-level capability. Individual DRM frames may still require a CPU upload.
    bool supports_dma_buf() const;
    bool is_open();
    bool present(const AVFrame &source, const std::vector<Eigen::Matrix3d> &rows, double fov, double pts_ms,
                RemapTiming &timing, StageTimes *times);

private:
    struct Impl;
    std::unique_ptr<Impl> impl;
};

} // namespace eis

#endif  // VULKAN_DISPLAY_HPP
