// SPDX-License-Identifier: GPL-3.0-or-later
#ifndef IMU_JSON_HPP
#define IMU_JSON_HPP

#include <Eigen/Core>
#include <filesystem>  // NOLINT(build/c++17) Required by the C++17 path API.
#include <fstream>
#include <optional>

namespace eis {

struct ImuSample {
    double time_ms;
    Eigen::Vector3d gyro_rad_s;
    Eigen::Vector3d accel;
};

class ImuJsonReader {
public:
    explicit ImuJsonReader(const std::filesystem::path &path);

    std::optional<ImuSample> read_through(double cutoff_ms);

private:
    std::ifstream file_;
    std::optional<double> pending_time_, previous_time_;
    bool ended_ = false;
};

} // namespace eis

#endif  // IMU_JSON_HPP
