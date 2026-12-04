// SPDX-License-Identifier: GPL-3.0-or-later
#pragma once

#include "input/config.hpp"
#include <memory>
#include <optional>

struct AVFrame;

namespace eis {

class VulkanDisplay {
public:
    explicit VulkanDisplay(const Config &config, bool profile = false);
    ~VulkanDisplay();

    bool is_open();
    bool present(const AVFrame &source, const std::vector<Eigen::Matrix3d> &rows, double fov, double pts_ms,
                 std::optional<double> &remap_ms);

private:
    struct Impl;
    std::unique_ptr<Impl> impl;
};

} // namespace eis
