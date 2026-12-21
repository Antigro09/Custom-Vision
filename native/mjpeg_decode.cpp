// Decode V4L2 Motion JPEG directly into a contiguous OpenCV-compatible buffer.
// Use the system JPEG decoder's default quality, idct and upsampling settings.
#include <pybind11/numpy.h>
#include <pybind11/pybind11.h>
#include <csetjmp>
#include <cstdio>
#include <stdexcept>
#include <jpeglib.h>
#include <jerror.h>

namespace py = pybind11;
namespace {
struct State {
    jpeg_decompress_struct image{};
    jpeg_error_mgr errors{};
    std::jmp_buf jump;
    char reason[JMSG_LENGTH_MAX]{};
    int padding_warnings = 0;
};

void fatal(j_common_ptr c) {
    auto& s = *static_cast<State*>(c->client_data);
    c->err->format_message(c, s.reason);
    std::longjmp(s.jump, 1);
}

void message(j_common_ptr c, int level) {
    if (level >= 0) return;  // Trace only.
    const auto& e = *c->err;
    auto& s = *static_cast<State*>(c->client_data);
    const int marker = e.msg_parm.i[1];
    const bool restart = marker >= JPEG_RST0 && marker < JPEG_RST0 + 8;
    const bool complete = marker == JPEG_EOI && s.image.output_height > 0 &&
                          s.image.output_scanline == s.image.output_height;
    if (e.msg_code == JWRN_EXTRANEOUS_DATA && (restart || complete)) {
        ++s.padding_warnings;
        return;
    }
    // Never publish partially decoded images for truncation, invalid Huffman
    // codes, unexpected restart numbers or other bitstream errors.
    fatal(c);
}

// All changing state lives in the caller. No C++ destructor crosses a longjmp.
bool unpack(State* s, const unsigned char* src, size_t size, unsigned char* dst,
            unsigned width, unsigned height) {
    jpeg_decompress_struct* c = &s->image;
    c->err = jpeg_std_error(&s->errors);
    s->errors.error_exit = fatal;
    s->errors.emit_message = message;
    c->client_data = s;
    if (setjmp(s->jump)) {
        jpeg_destroy_decompress(c);
        return false;
    }
    jpeg_create_decompress(c);
    jpeg_mem_src(c, src, size);
    if (jpeg_read_header(c, TRUE) != JPEG_HEADER_OK || c->image_width != width ||
            c->image_height != height || c->progressive_mode ||
            (c->num_components != 3 && c->num_components != 1)) {
        std::snprintf(s->reason, sizeof(s->reason), "Unexpected MJPEG dimensions or encoding");
        jpeg_destroy_decompress(c);
        return false;
    }
    c->out_color_space = JCS_EXT_BGR;
    if (!jpeg_start_decompress(c) || c->output_components != 3 ||
            c->output_width != width || c->output_height != height) {
        jpeg_destroy_decompress(c);
        return false;
    }
    while (c->output_scanline < height) {
        JSAMPROW rows[2];
        rows[0] = dst + static_cast<size_t>(c->output_scanline)*width*3;
        const bool two = c->output_scanline + 1 < height;
        if (two) rows[1] = rows[0] + width*3;
        if (!jpeg_read_scanlines(c, rows, two ? 2 : 1)) {
            jpeg_destroy_decompress(c);
            return false;
        }
    }
    const bool finished = jpeg_finish_decompress(c);
    jpeg_destroy_decompress(c);
    return finished;
}

py::tuple decode(const py::array_t<unsigned char, py::array::c_style>& data, int width, int height) {
    if (data.ndim() != 1 || data.size() < 4 || width < 1 || height < 1 ||
            width > 8192 || height > 8192 || data.data()[0] != 0xff || data.data()[1] != 0xd8)
        throw std::invalid_argument("Expected a complete MJPEG frame and valid dimensions");
    py::array_t<unsigned char> frame({height, width, 3});
    State state;
    auto* dst = frame.mutable_data();
    const auto* src = data.data();
    const auto n = static_cast<size_t>(data.size());
    {
        py::gil_scoped_release release;
        if (!unpack(&state, src, n, dst, width, height))
            throw std::invalid_argument(*state.reason ? state.reason : "Invalid MJPEG frame");
    }
    return py::make_tuple(frame, state.padding_warnings);
}
}
PYBIND11_MODULE(_mjpeg_decode, m) {
    m.def("decode", &decode, py::arg("bytes").noconvert(), py::arg("width"), py::arg("height"));
}
