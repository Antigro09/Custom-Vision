// Fused letterbox, BGR -> RGB and FP32 normalization.
// A 512-wide input scales 1280 pixels by 2/5. Preserve OpenCV INTER_LINEAR's
// intermediate integer rounding. A single round can change a model score.
#include <cuda_runtime.h>

namespace {
template<int Height>
__global__ void preprocess(const unsigned char* __restrict__ source, float* __restrict__ target) {
    static_assert(Height == 720 || Height == 800);
    constexpr int channels = 3;
    constexpr int size = 512;
    constexpr int plane = size * size;
    constexpr int topPad = (size - Height * 2 / 5) / 2;
    constexpr int stride = 1280 * channels;
    constexpr float scale = 1.0f / 255.0f;
    const int x = blockIdx.x * blockDim.x + threadIdx.x;
    const int y = blockIdx.y * blockDim.y + threadIdx.y;
    const int index = y * size + x;
    if (y < topPad || y >= size - topPad) {
        target[index] = target[index + plane] = target[index + 2 * plane] = 114 * scale;
        return;
    }

    // Pixel centers alternate between .75 and .25 in source coordinates.
    const int row = y - topPad;
    const int sx = (x / 2) * 5 + (x & 1) * 3;
    const int sy = (row / 2) * 5 + (row & 1) * 3;
    const int fx = (x & 1) ? 1 : 3;
    const int fy = (row & 1) ? 1 : 3;
    const auto* top = source + sy * stride + sx * channels;
    const auto* bottom = top + stride;
    #pragma unroll
    for (int c = 0; c < channels; ++c) {
        const int a = top[c] * (4 - fx) + top[channels + c] * fx;
        const int b = bottom[c] * (4 - fx) + bottom[channels + c] * fx;
        const int pixel = (((a * (4 - fy)) >> 2) + ((b * fy) >> 2) + 2) >> 2;
        const float value = static_cast<float>(pixel) * scale;
        target[index + (2 - c) * plane] = value;
    }
}

template<int H>
int launch(const unsigned char* source, float* target, cudaStream_t stream) {
    preprocess<H><<<dim3(16, 32), dim3(32, 16), 0, stream>>>(source, target);
    return cudaGetLastError();
}
}  // namespace

// Host dispatch is captured once. No per-pixel format or size checks.
extern "C" int cuda_preprocess_v1(const unsigned char* source, float* target, cudaStream_t stream,
                                  int width, int height) {
    if (!source || !target || width != 1280) return cudaErrorInvalidValue;
    if (height == 720) return launch<720>(source, target, stream);
    if (height == 800) return launch<800>(source, target, stream);
    return cudaErrorInvalidValue;
}
