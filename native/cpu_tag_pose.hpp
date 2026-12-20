#pragma once
// CPU IPPE and reprojection checks shared by the full detector and the
// pose-only binding. Neither path changes decoded corner order.
#include <pybind11/pybind11.h>
#include <pybind11/stl.h>
#include <opencv2/calib3d.hpp>
#include <opencv2/core.hpp>
#include <algorithm>
#include <array>
#include <cmath>
#include <limits>
#include <string>
#include <vector>

namespace py = pybind11;
using Corners = std::array<cv::Point2d, 4>;
using Vec3 = std::array<double, 3>;

struct Candidate { cv::Vec3d rvec{}, tvec{}; double error = std::numeric_limits<double>::infinity(); };
struct Pose {
    bool valid = false;
    std::string reason = "pnp_failed";
    Candidate best, alternate;
    bool has_alternate = false;
    // Ratio from the two original IPPE hypotheses, before LM refinement can
    // converge both to one solution. 1 means indistinguishable; 0 means distinct.
    double ambiguity = -1;
};

static Vec3 as_array(const cv::Vec3d& value) { return {value[0], value[1], value[2]}; }
static py::dict pose_dictionary(const Pose& pose) {
    py::dict result;
    result["pose_valid"] = pose.valid;
    if (!pose.valid) {
        result["pose_invalid_reason"] = pose.reason;
        if (std::isfinite(pose.best.error)) result["reprojection_error_px"] = pose.best.error;
        return result;
    }
    result["tvec_m"] = as_array(pose.best.tvec);
    result["rvec_rad"] = as_array(pose.best.rvec);
    result["distance_m"] = cv::norm(pose.best.tvec);
    result["reprojection_error_px"] = pose.best.error;
    result["pose_ambiguity"] = pose.ambiguity;
    if (pose.has_alternate) {
        result["alternate_tvec_m"] = as_array(pose.alternate.tvec);
        result["alternate_rvec_rad"] = as_array(pose.alternate.rvec);
        result["alternate_reprojection_error_px"] = pose.alternate.error;
    }
    return result;
}

struct CpuTagPose {
    const std::vector<cv::Point3d>& object_points_;
    const cv::Mat& camera_matrix_;
    const cv::Mat& distortion_;
    const double max_error_;

    double reprojection(Candidate& candidate, const Corners& image_points) const {
        for (int i = 0; i < 3; ++i) if (!std::isfinite(candidate.rvec[i]) || !std::isfinite(candidate.tvec[i])) return INFINITY;
        cv::Matx33d rotation;
        cv::Rodrigues(candidate.rvec, rotation);
        for (const auto& point : object_points_) {
            const auto transformed = rotation * cv::Vec3d(point.x, point.y, point.z) + candidate.tvec;
            if (transformed[2] <= 0) return INFINITY;
        }
        std::vector<cv::Point2d> projected;
        cv::projectPoints(object_points_, candidate.rvec, candidate.tvec, camera_matrix_, distortion_, projected);
        double sum = 0;
        for (int i = 0; i < 4; ++i) { const auto diff = projected[i] - image_points[i]; sum += diff.dot(diff); }
        return std::sqrt(sum / 4);
    }

    Pose estimate(const Corners& corners) const {
        Pose result;
        try {
            std::vector<cv::Vec3d> rvecs, tvecs;
            const std::vector<cv::Point2d> pixels(corners.begin(), corners.end());
            // IPPE's Rodrigues conversion can become singular for an exactly
            // frontal marker whose decoded frame is rotated pi in the image.
            // Choose a cyclic solver frame and map its rotation back afterward.
            // This never changes the public decoded corner order or tag frame.
            int shift = 0;
            for (int i = 1; i < 4; ++i)
                if (corners[i].y - corners[i].x > corners[shift].y - corners[shift].x) shift = i;
            std::vector<cv::Point2d> solver_pixels;
            solver_pixels.reserve(4);
            for (int i = 0; i < 4; ++i) solver_pixels.push_back(corners[(i + shift) % 4]);
            const double angle = shift * CV_PI / 2;
            const cv::Matx33d restore(std::cos(angle), -std::sin(angle), 0,
                                     std::sin(angle), std::cos(angle), 0, 0, 0, 1);
            if (!cv::solvePnPGeneric(object_points_, solver_pixels, camera_matrix_, distortion_, rvecs, tvecs,
                                     false, cv::SOLVEPNP_IPPE_SQUARE)) return result;
            std::vector<Candidate> candidates;
            for (size_t i = 0; i < rvecs.size(); ++i) {
                Candidate candidate{rvecs[i], tvecs[i]};
                cv::Matx33d solver_rotation;
                cv::Rodrigues(candidate.rvec, solver_rotation);
                cv::Rodrigues(solver_rotation * restore, candidate.rvec);
                candidate.error = reprojection(candidate, corners);
                if (std::isfinite(candidate.error)) candidates.push_back(candidate);
            }
            if (candidates.empty()) return result;
            std::sort(candidates.begin(), candidates.end(), [](const Candidate& a, const Candidate& b) { return a.error < b.error; });
            result.best = candidates[0];
            if (candidates.size() > 1) {
                result.has_alternate = true;
                result.alternate = candidates[1];
                result.ambiguity = candidates[1].error < 1e-9 ? 1.0 : std::clamp(candidates[0].error / candidates[1].error, 0.0, 1.0);
            }
            // Refine only the best IPPE hypothesis; preserve the alternate and
            // original ambiguity rather than collapsing two starts to one pose.
            Candidate refined = result.best;
            if (cv::solvePnP(object_points_, pixels, camera_matrix_, distortion_, refined.rvec, refined.tvec,
                             true, cv::SOLVEPNP_ITERATIVE)) {
                refined.error = reprojection(refined, corners);
                if (std::isfinite(refined.error) && refined.error < result.best.error) result.best = refined;
            }
            if (result.best.error > max_error_) { result.reason = "reprojection_error"; return result; }
            result.valid = true;
            result.reason.clear();
        } catch (const cv::Exception&) { return result; }
        return result;
    }
};
