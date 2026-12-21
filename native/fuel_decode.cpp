// Raw one-class or joint FUEL/robot YOLO head. Exact FP32 letterbox reversal and greedy NMS.
// TensorRT owns the output buffer until this synchronous call returns.
#include <pybind11/numpy.h>
#include <pybind11/pybind11.h>
#include <algorithm>
#include <cmath>
#include <stdexcept>
#include <vector>

namespace py = pybind11;
namespace {
struct Box {
    float x0, y0, x1, y1, score, area;
    size_t count = 1;
    bool robot = false;
};

// Only numeric boxes have been materialized. Merge before allocating Python
// objects, calculating calibrated bearings or serializing the frame.
void groupFuel(std::vector<Box>& hits) {
    if (hits.size() < 2) return;
    struct Span { double left, right, x, y, r; size_t index; };
    std::vector<Span> spans;
    spans.reserve(hits.size());
    std::vector<size_t> parent(hits.size());
    for (size_t i = 0; i < hits.size(); ++i) {
        parent[i] = i;
        const auto &b = hits[i];
        if (b.robot) continue;
        const double x = (double(b.x0) + b.x1)*.5, y = (double(b.y0) + b.y1)*.5;
        const double r = .65*std::max(double(b.x1)-b.x0, double(b.y1)-b.y0);
        spans.push_back({x-r,x+r,x,y,r,i});
    }
    auto root = [&](size_t i) {
        while (parent[i] != i) {
            parent[i] = parent[parent[i]];
            i = parent[i];
        }
        return i;
    };
    std::sort(spans.begin(), spans.end(), [](const Span& a, const Span& b){return a.left < b.left;});
    for (auto p = spans.begin(); p != spans.end(); ++p) {
        for (auto q = p+1; q != spans.end() && q->left <= p->right; ++q) {
            if (std::max(p->r,q->r) > 1.8*std::min(p->r,q->r)) continue;
            const double dx = p->x-q->x, dy = p->y-q->y, radius = p->r+q->r;
            if (dx*dx + dy*dy > radius*radius) continue;
            size_t i = root(p->index), j = root(q->index);
            if (i != j) parent[std::max(i,j)] = std::min(i,j);
        }
    }
    // The earliest member has the highest score. Preserve its ordering.
    for (size_t i = 0; i < hits.size(); ++i) {
        const auto j = root(i);
        if (j == i) continue;
        auto& group = hits[j];
        auto& b = hits[i];
        group.x0 = std::min(group.x0, b.x0); group.y0 = std::min(group.y0, b.y0);
        group.x1 = std::max(group.x1, b.x1); group.y1 = std::max(group.y1, b.y1);
        group.count++;
        b.count = 0;
    }
    hits.erase(std::remove_if(hits.begin(), hits.end(), [](const Box& b){return !b.count;}), hits.end());
}

// Fast negative check for the optional zoom pass. An affirmative answer
// still needs the spatial and confidence checks in fuel_refine.py.
bool mayHaveCluster(const py::array_t<float, py::array::c_style>& raw, float floor, float size) {
    if (raw.ndim() != 3 || raw.shape(0) != 1 || raw.shape(1) != 5 ||
        raw.shape(2) < 4) return false;
    const auto n = raw.shape(2);
    const float *w = raw.data()+2*n, *h = w+n, *scores = h+n;
    int count = 0;
    for (py::ssize_t i = 0; i < n; ++i)
        if (scores[i] >= floor && w[i] > 2 && h[i] > 2 &&
            w[i] <= size && h[i] <= size && ++count == 4) return true;
    return false;
}

// A small, opt-in yellow FUEL check. A sparse stroke and a narrow diagonal
// can otherwise receive high scores. Keep these rules in sync with fuel_groups.py.
bool plausible(const Box& box, const unsigned char* bgr, int width) {
    int yellow = 0, n = 0, center = 0, sx = 0, sy = 0, xx = 0, yy = 0, xy = 0;
    int columns[9];
    for (int i = 0; i < 9; ++i)
        columns[i] = int(box.x0+(i+1)*(double(box.x1)-box.x0)/10);
    for (int j = 0; j < 9; ++j) {
        const int row = int(box.y0+(j+1)*(double(box.y1)-box.y0)/10);
        for (int i = 0; i < 9; ++i) {
            const auto* p = bgr+3*(size_t(row)*width+columns[i]);
            const int b = p[0], g = p[1], r = p[2];
            const bool gold = r-b >= 20 && g-b >= 14 && r*5 >= g*4 && g*2 >= r;
            if (!gold && !(r > 235 && g > 226 && b > 180)) continue;
            const int x = i-4, y = j-4;
            yellow += gold;
            center += std::abs(x) <= 2 && std::abs(y) <= 2;
            ++n; sx += x; sy += y; xx += x*x; yy += y*y; xy += x*y;
        }
    }
    if (yellow < 6 || n < 60 || center < 22) return false;
    // Require the smaller covariance eigenvalue to be at least 0.36 of the
    // larger. Use a squared integer comparison for reproducible decisions.
    const long long a = n*xx-sx*sx, b = n*yy-sy*sy, c = n*xy-sx*sy;
    return 289*((a-b)*(a-b)+4*c*c) <= 64*(a+b)*(a+b);
}

bool overlaps(const Box &a, const Box &b, float threshold) {
    const float dx = std::min(a.x1, b.x1) - std::max(a.x0, b.x0);
    if (dx <= 0) return false;
    const float dy = std::min(a.y1, b.y1) - std::max(a.y0, b.y0);
    if (dy <= 0) return false;
    const float intersection = dx * dy;
    const float total = a.area + b.area - intersection;
    return total > 0 && intersection / total > threshold;
}

py::list decode(const py::array_t<float, py::array::c_style>& raw, const py::str& label,
                int width, int height, float sx, float sy, int left, int top,
                float cutoff, float threshold, bool group_fuel, const py::object& image, bool joint) {
    if (raw.ndim() != 3 || raw.shape(0) != 1 || raw.shape(1) != (joint ? 6 : 5) ||
        width <= 0 || height <= 0 || !(std::isfinite(sx) && sx > 0) ||
        !(std::isfinite(sy) && sy > 0) || !(cutoff >= 0 && cutoff <= 1) ||
        !(threshold >= 0 && threshold <= 1))
        throw std::invalid_argument(joint ? "Expected [1,6,N] and valid transform and thresholds" :
                                    "Expected contiguous [1,5,N] and a valid letterbox and thresholds");
    if (joint && !label.equal(py::str("fuel")))
        throw std::invalid_argument("Joint classes must be fuel then robot");
    const unsigned char* bgr = nullptr;
    if (!image.is_none()) {
        using Image = py::array_t<unsigned char, py::array::c_style>;
        if (!Image::check_(image))
            throw std::invalid_argument("Expected contiguous uint8 BGR image");
        const auto frame = py::reinterpret_borrow<Image>(image);
        if (frame.ndim() != 3 || frame.shape(2) != 3 || frame.shape(1) != width ||
                frame.shape(0) != height || width > 8192 || height > 8192)
            throw std::invalid_argument("Color check needs the source image at the original resolution");
        bgr = frame.data();
    }
    const auto count = raw.shape(2);
    py::list output;
    if (count == 0) return output;
    const float *cx = raw.data(), *cy = cx + count, *w = cy + count, *h = w + count, *scores = h + count;
    std::vector<Box> hits;
    {
        py::gil_scoped_release release;
        // Most scores are background. Check geometry only for qualified rows
        // or invalid probabilities, mirroring decode_yolo_output's finite mask.
        for (py::ssize_t i = 0; i < count; ++i) {
            const float f = scores[i], r = joint ? scores[count + i] : 0.f;
            if (f >= 0 && r >= 0 && f < cutoff && r < cutoff) continue;
            if (!std::isfinite(f) || !std::isfinite(r) || !std::isfinite(cx[i]) || !std::isfinite(cy[i]) ||
                !std::isfinite(w[i]) || !std::isfinite(h[i])) continue;
            const float p = std::max(f, r);
            if (f < 0 || r < 0 || p > 1)
                throw std::invalid_argument("YOLO class scores must be probabilities in [0,1]");
            const auto x = [&](float a) { return std::clamp((a-left)/sx, 0.f, float(width)); };
            const auto y = [&](float a) { return std::clamp((a-top)/sy, 0.f, float(height)); };
            const float x0 = x(cx[i] - w[i]*.5f), x1 = x(cx[i] + w[i]*.5f);
            const float y0 = y(cy[i] - h[i]*.5f), y1 = y(cy[i] + h[i]*.5f);
            if (x1 > x0 && y1 > y0)
                hits.push_back({x0,y0,x1,y1,p,(x1-x0)*(y1-y0),1,r > f});
        }
        std::stable_sort(hits.begin(), hits.end(), [](const Box& a, const Box& b) {
            return a.score > b.score;
        });
        // Compact in place. Only compare with accepted boxes. Match the
        // reference's strict > test on clipped image coordinates.
        size_t accepted = 0;
        for (size_t i = 0; i < hits.size(); ++i) {
            bool duplicate = false;
            for (size_t j = 0; j < accepted; ++j) {
                if (hits[i].robot == hits[j].robot && overlaps(hits[i], hits[j], threshold)) { duplicate = true; break; }
            }
            if (!duplicate) hits[accepted++] = hits[i];
        }
        hits.resize(accepted);
        if (bgr) {
            hits.erase(std::remove_if(hits.begin(), hits.end(), [&](const Box& box) {
                return !box.robot && !plausible(box, bgr, width);
            }), hits.end());
        }
        if (group_fuel) groupFuel(hits);
    }
    for (const auto& b : hits) {
        const double x0=b.x0, y0=b.y0, x1=b.x1, y1=b.y1;
        py::dict item;
        item["class_id"] = int(b.robot);
        item["label"] = b.robot ? py::str("robot") : label;
        item["confidence"] = b.score;
        item["bbox_xyxy"] = py::list(py::make_tuple(x0, y0, x1, y1));
        item["center"] = py::list(py::make_tuple((x0+x1)/2, (y0+y1)/2));
        item["area_fraction"] = (x1-x0)*(y1-y0)/(double(width)*height);
        if (b.count > 1) item["ball_count"] = b.count;
        item["confidence_kind"] = b.count > 1 ? "max_member_score" : "model_score";
        output.append(item);
    }
    return output;
}
}

PYBIND11_MODULE(_fuel_decode, module) {
    module.attr("supports_joint") = true;
    module.def("may_have_cluster", &mayHaveCluster, py::arg("raw").noconvert(),
               py::arg("floor"), py::arg("size"));
    module.def("decode", &decode, py::arg("raw").noconvert(), py::arg("label"),
               py::arg("width"), py::arg("height"), py::arg("sx"), py::arg("sy"),
               py::arg("left"), py::arg("top"), py::arg("cutoff"), py::arg("threshold"),
               py::arg("group_fuel") = false, py::arg("image") = py::none(),
               py::arg("joint") = false);
}
