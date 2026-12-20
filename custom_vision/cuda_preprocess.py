"""Verified CUDA letterbox for 1280-wide BGR camera frames.

The caller owns the pinned input, device tensors, stream, execution context
and lock. No pointers cross engine lifetimes. Other input sizes continue to
use the general OpenCV letterbox implementation.
"""
import ctypes as ct
from pathlib import Path
import numpy as np


INPUT_SHAPES = frozenset({(720, 1280, 3), (800, 1280, 3)})


def source_shape(camera):
    """Shape at the detector, after splitting/rectifying a stereo pair."""
    if camera is None:
        return (720, 1280, 3)
    width = camera["width"]
    if "stereo" in camera:
        from .stereo import is_dual
        if not is_dual(camera["stereo"]):
            width //= 2
    return (camera["height"], width, 3)


class CudaPreprocess:

    def __init__(self, engine, probe, reference, *, graph=True):
        if engine.input_shape != (1, 3, 512, 512) or engine.input_dtype != np.float32:
            raise ValueError("CUDA preprocessing requires a static 512 x 512 FP32 input")
        if probe.shape not in INPUT_SHAPES or probe.dtype != np.uint8:
            raise ValueError("Expected uint8 BGR at 1280 x 720 or 1280 x 800")
        self.shape = probe.shape
        self.cuda = engine._cuda
        self.stream = engine._stream
        self.plan = ct.c_void_p()
        # Reuse the larger pinned FP32 host input as mapped camera staging.
        host = engine._host[engine.input_name]
        self.staging = host.view(np.uint8).reshape(-1)[:probe.size].reshape(self.shape)
        self.mapped = ct.c_void_p()
        self.target = engine._device[engine.input_name]
        kernel = Path(__file__).resolve().parents[1] / 'build' / 'cuda_preprocess.so'
        if not kernel.is_file():
            raise RuntimeError("Build the optional Jetson kernel with scripts/build_cuda_preprocess.sh")
        self.pack = ct.CDLL(str(kernel)).cuda_preprocess_v1
        ptr, ref = ct.c_void_p, ct.POINTER(ct.c_void_p)
        self.pack.argtypes = [ptr, ptr, ptr, ct.c_int, ct.c_int]
        self.pack.restype = ct.c_int
        for function, signature in (
            ("cudaHostGetDevicePointer", [ref, ptr, ct.c_uint]),
            ("cudaStreamBeginCapture", [ptr, ct.c_int]),
            ("cudaStreamEndCapture", [ptr, ref]),
            ("cudaGraphInstantiateWithFlags", [ref, ptr, ct.c_ulonglong]),
            ("cudaGraphLaunch", [ptr, ptr]),
            ("cudaGraphExecDestroy", [ptr]),
            ("cudaGraphDestroy", [ptr]),
        ):
            fn = getattr(self.cuda.lib, function)
            fn.argtypes, fn.restype = signature, ct.c_int
        lib, check = self.cuda.lib, self.cuda.check
        check(lib.cudaHostGetDevicePointer(ct.byref(self.mapped), host.ctypes.data, 0), "map camera input")
        # Check *all* values (including padding and channel order) against the
        # installed OpenCV before the first camera read. No tolerance or fast math.
        np.copyto(self.staging, probe)
        self._pack()
        check(lib.cudaMemcpyAsync(host.ctypes.data, self.target, host.nbytes, 2, self.stream),
              "read back preprocess test tensor")
        check(lib.cudaStreamSynchronize(self.stream), "verify GPU preprocessing")
        if not np.array_equal(host, reference):
            raise RuntimeError("CUDA input differs from OpenCV. Disable cuda_preprocess for this build.")
        np.copyto(self.staging, probe)
        self._pack()
        engine._enqueue()
        check(lib.cudaStreamSynchronize(self.stream), "warm up TensorRT")
        if graph:
            recording = ptr()
            # Only capture work on this thread's non-blocking stream.
            check(lib.cudaStreamBeginCapture(self.stream, 1), "begin capture")
            try:
                try:
                    self._pack()
                    engine._enqueue()
                finally:
                    status = lib.cudaStreamEndCapture(self.stream, ct.byref(recording))
                check(status, "end capture")
                check(lib.cudaGraphInstantiateWithFlags(ct.byref(self.plan), recording, 0), "create replay")
            finally:
                if recording.value:
                    lib.cudaGraphDestroy(recording)

    def _pack(self):
        height, width = self.shape[:2]
        self.cuda.check(self.pack(self.mapped, self.target, self.stream, width, height),
                        "pack camera frame")

    def submit(self, frame, enqueue):
        if frame.shape != self.shape or frame.dtype != np.uint8:
            raise ValueError(f"Expected uint8 camera input shaped {self.shape}")
        np.copyto(self.staging, frame)
        if self.plan.value:
            self.cuda.check(self.cuda.lib.cudaGraphLaunch(self.plan, self.stream), "launch preprocessing graph")
        else:
            self._pack()
            enqueue()

    def close(self):
        if self.plan.value:
            self.cuda.lib.cudaGraphExecDestroy(self.plan)
            self.plan = ct.c_void_p()
        self.staging = None
