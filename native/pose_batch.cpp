// Solve the accepted Pupil corners together. No second detector, tag family
// table, CUDA context, or change to OpenCV's process-wide thread settings.
#include "cpu_tag_pose.hpp"
#include <pybind11/numpy.h>
#include <utility>

namespace {
using Array = py::array_t<double, py::array::c_style | py::array::forcecast>;

cv::Mat checked_matrix(const Array& input, int rows, int cols) {
    if (input.size() != rows * cols) throw py::value_error("Invalid calibration shape");
    cv::Mat matrix(rows, cols, CV_64F);
    std::copy_n(input.data(), rows * cols, matrix.ptr<double>());
    if (!cv::checkRange(matrix)) throw py::value_error("Expected finite calibration");
    return matrix;
}

class PoseBatch {
public:
    PoseBatch(double size, const Array& camera, const Array& distortion, double limit)
        : limit_(limit) {
        if (!std::isfinite(size) || size <= 0 || !std::isfinite(limit) || limit <= 0)
            throw py::value_error("Expected a positive tag size and reprojection limit");
        if (camera.ndim() != 2 || camera.shape(0) != 3 || camera.shape(1) != 3)
            throw py::value_error("Expected 3x3 intrinsics");
        auto n = distortion.size();
        if (n != 4 && n != 5 && n != 8 && n != 12 && n != 14)
            throw py::value_error("Unsupported pinhole distortion");
        camera_ = checked_matrix(camera, 3, 3);
        distortion_ = checked_matrix(distortion, 1, static_cast<int>(n));
        const double h = size * 0.5;
        points_ = {{-h, h, 0.}, {h, h, 0.}, {h, -h, 0.}, {-h, -h, 0.}};
    }

    py::list solve(const Array& input) const {
        if (input.ndim() != 3 || input.shape(1) != 4 || input.shape(2) != 2 || input.shape(0) > 4096)
            throw py::value_error("Expected up to 4096 sets of four image corners");
        const std::size_t n = static_cast<std::size_t>(input.shape(0));
        std::vector<Corners> corners(n);
        const auto* src = input.data();
        for (auto& tag : corners) {
            for (auto& point : tag) {
                if (!std::isfinite(src[0]) || !std::isfinite(src[1]))
                    throw py::value_error("Expected finite corners");
                point = {src[0], src[1]};
                src += 2;
            }
        }
        std::vector<Pose> results(n);
        {
            py::gil_scoped_release release;
            const CpuTagPose solver{points_, camera_, distortion_, limit_};
            for (std::size_t i = 0; i < n; ++i) results[i] = solver.estimate(corners[i]);
        }
        py::list out;
        for (const auto& pose : results) {
            auto row = pose_dictionary(pose);
            if (!pose.valid && pose.ambiguity >= 0) row["pose_ambiguity"] = pose.ambiguity;
            row["pose_attempted"] = true;
            row["pose_device"] = "cpu";
            row["pose_source"] = "single_tag_pnp";
            out.append(std::move(row));
        }
        return out;
    }

private:
    std::vector<cv::Point3d> points_;
    cv::Mat camera_, distortion_;
    const double limit_;
};
} // namespace

PYBIND11_MODULE(_pose_batch, module) {
    py::class_<PoseBatch>(module, "PoseBatch")
        .def(py::init<double, const Array&, const Array&, double>())
        .def("solve", &PoseBatch::solve);
}
