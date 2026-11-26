// SPDX-License-Identifier: GPL-3.0-or-later
#include "motion/optical_correction.hpp"
#include "lens/fisheye.hpp"
#include <Eigen/SVD>
#include <algorithm>
#include <cmath>
#include <opencv2/imgproc.hpp>
#include <opencv2/video/tracking.hpp>
#include <random>

namespace eis {

namespace {

struct RayPair {
    Eigen::Vector3d previous, current;
};

Eigen::Matrix3d fit_rotation(const Eigen::Matrix3d &covariance) {
    Eigen::JacobiSVD<Eigen::Matrix3d> svd(covariance, Eigen::ComputeFullU | Eigen::ComputeFullV);
    Eigen::Matrix3d u = svd.matrixU();
    if ((u * svd.matrixV().transpose()).determinant() < 0)
        u.col(2) *= -1;
    return u * svd.matrixV().transpose();
}

std::optional<Eigen::Quaterniond> estimate_rotation(const std::vector<RayPair> &pairs) {
    constexpr size_t min_tracks = 20;
    // A chord of 0.015 on the unit sphere is about 0.86 degrees.
    constexpr double inlier_error_squared = 0.015 * 0.015;
    if (pairs.size() < min_tracks)
        return std::nullopt;

    std::mt19937 rng(42);
    std::uniform_int_distribution<size_t> pick(0, pairs.size() - 1);
    size_t best_count = 0;
    Eigen::Matrix3d best_covariance = Eigen::Matrix3d::Zero();
    for (int trial = 0; trial < 64; ++trial) {
        const auto a = pick(rng), b = pick(rng), c = pick(rng);
        if (a == b || b == c || a == c)
            continue;

        Eigen::Matrix3d covariance = Eigen::Matrix3d::Zero();
        for (auto index : {a, b, c})
            covariance += pairs[index].current * pairs[index].previous.transpose();
        const Eigen::Matrix3d rotation = fit_rotation(covariance);

        size_t count = 0;
        covariance.setZero();
        for (const auto &pair : pairs) {
            if ((rotation * pair.previous - pair.current).squaredNorm() > inlier_error_squared)
                continue;
            covariance += pair.current * pair.previous.transpose();
            ++count;
        }
        if (count > best_count) {
            best_count = count;
            best_covariance = covariance;
        }
    }

    if (best_count < min_tracks || best_count * 5 < pairs.size() * 3)
        return std::nullopt;
    return Eigen::Quaterniond(fit_rotation(best_covariance)).normalized();
}

std::vector<RayPair> track_rays(const Config &config, const cv::Mat &previous, const cv::Mat &current,
                                const cv::Size &full_size) {
    std::vector<cv::Point2f> from, to, back;
    cv::goodFeaturesToTrack(previous, from, 300, 0.01, 8);
    if (from.empty())
        return {};

    std::vector<unsigned char> forward_ok, backward_ok;
    cv::calcOpticalFlowPyrLK(previous, current, from, to, forward_ok, cv::noArray());
    cv::calcOpticalFlowPyrLK(current, previous, to, back, backward_ok, cv::noArray());

    const double sx = double(full_size.width) / current.cols;
    const double sy = double(full_size.height) / current.rows;
    auto unproject = [&](const cv::Point2f &p) {
        return lens_unproject(config, {(p.x + 0.5) * sx - 0.5, (p.y + 0.5) * sy - 0.5});
    };

    std::vector<RayPair> pairs;
    pairs.reserve(from.size());
    for (size_t i = 0; i < from.size(); ++i) {
        if (!forward_ok[i] || !backward_ok[i] || cv::norm(back[i] - from[i]) > 1 ||
            !cv::Rect2f(0, 0, current.cols, current.rows).contains(to[i]))
            continue;

        auto a = unproject(from[i]);
        auto b = unproject(to[i]);
        if (a && b)
            pairs.push_back({*a, *b});
    }
    return pairs;
}

} // namespace

std::optional<Eigen::Quaterniond> OpticalCorrection::update(
    const cv::Mat &luma, const std::optional<Eigen::Quaterniond> &imu_pose, const Eigen::Quaterniond &target) {
    if (!imu_pose) {
        previous_pose_.reset();
        return std::nullopt;
    }

    const double scale = std::min(1.0, 640.0 / std::max(luma.cols, luma.rows));
    const cv::Size size(cvRound(luma.cols * scale), cvRound(luma.rows * scale));
    if (std::min(size.width, size.height) < 24) {
        previous_pose_.reset();
        return std::nullopt;
    }

    cv::resize(luma, current_luma_, size, 0, 0, cv::INTER_AREA);
    std::optional<Eigen::Quaterniond> adjusted;
    if (previous_pose_ && previous_luma_.size() == size) {
        const auto visual = estimate_rotation(track_rays(config_, previous_luma_, current_luma_, luma.size()));
        if (visual) {
            // The measured rotation maps previous camera rays into the current camera.
            const Eigen::Quaterniond measured_pose = *previous_pose_ * visual->conjugate();
            if (imu_pose->angularDistance(measured_pose) <= 3 * CV_PI / 180) {
                const auto blended_pose = imu_pose->slerp(0.5, measured_pose);
                // Fold the source-pose correction into the target for the existing inverse map.
                adjusted = (*imu_pose * blended_pose.conjugate() * target).normalized();
            }
        }
    }

    std::swap(previous_luma_, current_luma_);
    previous_pose_ = imu_pose;
    return adjusted;
}

} // namespace eis
