"""GPU letterbox for the TensorRT input: uint8 BGR frame -> float32 RGB tensor (+ uint8 tracker image).

The CPU path (realtime.prepare_frame) spends about 12 ms in cv2.resize(INTER_AREA) of a 720p frame
and 3 ms building the padded float tensor (Nano 2GB, three OpenCV workers, 2026-11-14). Here the
frame is copied to the GPU once and one kernel computes OpenCV's INTER_AREA weights, writes the
normalised RGB tensor straight into the engine's input binding and, optionally, the uint8 BGR tracker
image that BoT-SORT, target flow and the preview use. The kernel is compiled at start-up with NVRTC
(CUDA 10.2 ships libnvrtc), so no PyCUDA or build step is needed.

Downscaling on both axes reproduces cv2.resize(..., INTER_AREA) (same weight tables, float
accumulation order and round-half-even); verify on the target with verify_gpu_preprocess.py.
Enlargement uses OpenCV's INTER_AREA zoom coefficients in floating point and can differ by one grey
level from OpenCV's fixed-point bilinear code.
"""
import ctypes as ct
import struct

import numpy as np

PAD_VALUE = 114

KERNEL_SOURCE = r'''
// Per-axis tables come from axis_table() on the host: index pair (first, last) and three weights.
// Area path: source cells first-1 (partial, w0), [first, last) (w1 each), last (partial, w2).
// Enlargement path: bilinear between first and last with fraction w0.
__device__ __forceinline__ void area_row(const unsigned char* row, int x1, int x2, float wf, float wm,
                                         float wl, float* h) {
    // Horizontal sum in OpenCV's order: first partial pixel, whole pixels, last partial pixel.
    float a = 0.f, b = 0.f, c = 0.f;
    if (wf != 0.f) {
        const unsigned char* p = row + (x1 - 1) * 3;
        a = __fmul_rn((float)p[0], wf); b = __fmul_rn((float)p[1], wf); c = __fmul_rn((float)p[2], wf);
    }
    for (int x = x1; x < x2; ++x) {
        const unsigned char* p = row + x * 3;
        a = __fadd_rn(a, __fmul_rn((float)p[0], wm));
        b = __fadd_rn(b, __fmul_rn((float)p[1], wm));
        c = __fadd_rn(c, __fmul_rn((float)p[2], wm));
    }
    if (wl != 0.f) {
        const unsigned char* p = row + x2 * 3;
        a = __fadd_rn(a, __fmul_rn((float)p[0], wl));
        b = __fadd_rn(b, __fmul_rn((float)p[1], wl));
        c = __fadd_rn(c, __fmul_rn((float)p[2], wl));
    }
    h[0] = a; h[1] = b; h[2] = c;
}

extern "C" __global__ void letterbox(
        const unsigned char* __restrict__ src, int src_stride, int src_x, int src_y,
        int out_w, int out_h, int area,
        const int* __restrict__ x_index, const float* __restrict__ x_weight,
        const int* __restrict__ y_index, const float* __restrict__ y_weight,
        float* __restrict__ tensor, int tensor_w, int tensor_h, int left, int top,
        unsigned char* __restrict__ image) {
    int dx = blockIdx.x * blockDim.x + threadIdx.x;
    int dy = blockIdx.y * blockDim.y + threadIdx.y;
    if (dx >= out_w || dy >= out_h) return;
    const unsigned char* base = src + (size_t)src_y * src_stride + (size_t)src_x * 3;
    int x1 = x_index[2 * dx], x2 = x_index[2 * dx + 1], y1 = y_index[2 * dy], y2 = y_index[2 * dy + 1];
    float xf = x_weight[3 * dx], xm = x_weight[3 * dx + 1], xl = x_weight[3 * dx + 2];
    float yf = y_weight[3 * dy], ym = y_weight[3 * dy + 1], yl = y_weight[3 * dy + 2];
    float sum[3] = {0.f, 0.f, 0.f}, h[3];
    if (area == 2) {
        // OpenCV resizeAreaFast for integer scales: integer block sum; 2x2 rounds half up (SIMD path),
        // other block sizes round sum * (1/area) half to even.
        int count = (x2 - x1) * (y2 - y1);
        int total[3] = {0, 0, 0};
        for (int y = y1; y < y2; ++y) {
            const unsigned char* row = base + (size_t)y * src_stride;
            for (int x = x1; x < x2; ++x) {
                total[0] += row[x * 3]; total[1] += row[x * 3 + 1]; total[2] += row[x * 3 + 2];
            }
        }
        for (int c = 0; c < 3; ++c)
            sum[c] = count == 4 ? (float)((total[c] + 2) >> 2) : __fmul_rn((float)total[c], 1.f / count);
    } else if (area) {
        if (yf != 0.f) {
            area_row(base + (size_t)(y1 - 1) * src_stride, x1, x2, xf, xm, xl, h);
            for (int c = 0; c < 3; ++c) sum[c] = __fmul_rn(yf, h[c]);
        }
        for (int y = y1; y < y2; ++y) {
            area_row(base + (size_t)y * src_stride, x1, x2, xf, xm, xl, h);
            for (int c = 0; c < 3; ++c) sum[c] = __fadd_rn(sum[c], __fmul_rn(ym, h[c]));
        }
        if (yl != 0.f) {
            area_row(base + (size_t)y2 * src_stride, x1, x2, xf, xm, xl, h);
            for (int c = 0; c < 3; ++c) sum[c] = __fadd_rn(sum[c], __fmul_rn(yl, h[c]));
        }
    } else {
        const unsigned char* r0 = base + (size_t)y1 * src_stride;
        const unsigned char* r1 = base + (size_t)y2 * src_stride;
        for (int c = 0; c < 3; ++c) {
            float a = r0[x1 * 3 + c], b = r0[x2 * 3 + c], d = r1[x1 * 3 + c], e = r1[x2 * 3 + c];
            float upper = a + (b - a) * xf, lower = d + (e - d) * xf;
            sum[c] = upper + (lower - upper) * yf;
        }
    }
    unsigned char value[3];
    for (int c = 0; c < 3; ++c) value[c] = (unsigned char)min(255, max(0, __float2int_rn(sum[c])));
    if (image) {
        unsigned char* out = image + ((size_t)dy * out_w + dx) * 3;
        out[0] = value[0]; out[1] = value[1]; out[2] = value[2];
    }
    if (tensor) {
        size_t plane = (size_t)tensor_w * tensor_h, at = (size_t)(top + dy) * tensor_w + left + dx;
        // BGR source -> RGB planes, scaled like the CPU path (uint8 / 255).
        tensor[at] = value[2] / 255.f;
        tensor[plane + at] = value[1] / 255.f;
        tensor[2 * plane + at] = value[0] / 255.f;
    }
}
'''


def fit_size(width, height, input_shape):
    """Same rounding as realtime.fit_frame: the largest aspect-preserving size inside input_shape."""
    target_height, target_width = input_shape
    scale = min(float(target_width) / width, float(target_height) / height)
    return max(1, int(round(width * scale))), max(1, int(round(height * scale)))


def letterbox_offsets(size, input_shape):
    target_height, target_width = input_shape
    return (target_width - size[0]) // 2, (target_height - size[1]) // 2


def uses_area(source_size, out_size):
    """Kernel mode of cv2.resize(INTER_AREA): 0 enlargement (bilinear), 1 cell averaging, 2 integer blocks.

    OpenCV averages cells only when neither axis is enlarged, and uses a separate integer path when
    both scale factors are whole numbers.
    """
    scales = [1. / (float(d) / s) for s, d in zip(source_size, out_size)]
    if not all(scale >= 1 for scale in scales):
        return 0
    return 2 if all(abs(scale - int(scale)) < np.finfo(float).eps for scale in scales) else 1


def axis_table(ssize, dsize, area):
    """Per destination index: int32 (first, last) source indices and float32 (w0, w1, w2).

    area=2 (integer scale) gives each block [first, last) and no weights.
    area=1 follows OpenCV computeResizeAreaTab (double arithmetic, weights cast to float):
    partial cell first-1 with w0, whole cells [first, last) with w1, partial cell last with w2.
    area=0 follows OpenCV's INTER_AREA enlargement: bilinear between first and last, fraction w0.
    """
    scale = 1. / (float(dsize) / ssize)
    index = np.zeros((dsize, 2), np.int32)
    weight = np.zeros((dsize, 3), np.float32)
    if area == 2:
        step = int(round(scale))
        index[:, 0] = np.arange(dsize) * step
        index[:, 1] = index[:, 0] + step
        return index, weight
    for d in range(dsize):
        if area:
            fs1 = d * scale
            fs2 = fs1 + scale
            cell = min(scale, ssize - fs1)
            i1, i2 = int(np.ceil(fs1)), int(np.floor(fs2))
            i2 = min(i2, ssize - 1)
            i1 = min(i1, i2)
            index[d] = i1, i2
            weight[d, 0] = (i1 - fs1) / cell if i1 - fs1 > 1e-3 else 0.
            weight[d, 1] = 1. / cell
            weight[d, 2] = min(min(fs2 - i2, 1.), cell) / cell if fs2 - i2 > 1e-3 else 0.
        else:
            s = int(np.floor(d * scale))
            f = np.float32((d + 1) - (s + 1) * (float(dsize) / ssize))
            f = np.float32(0.) if f <= 0 else f - np.float32(np.floor(f))
            if s >= ssize - 1:
                s, f = ssize - 1, np.float32(0.)
            index[d] = s, min(s + 1, ssize - 1)
            weight[d, 0] = f
    return index, weight


def reference_resize(source, out_size):
    """NumPy model of the kernel's arithmetic (float32, same order); for tests off the GPU."""
    height, width = source.shape[:2]
    out_w, out_h = out_size
    area = uses_area((width, height), out_size)
    (xi, xw), (yi, yw) = axis_table(width, out_w, area), axis_table(height, out_h, area)
    src = source.astype(np.float32)
    if area == 2:
        sx, sy = xi[0, 1] - xi[0, 0], yi[0, 1] - yi[0, 0]
        total = source[:out_h * sy, :out_w * sx].astype(np.int64).reshape(out_h, sy, out_w, sx, 3).sum(axis=(1, 3))
        if sx * sy == 4:
            return ((total + 2) >> 2).astype(np.uint8)
        return np.clip(np.rint(total.astype(np.float32) * np.float32(1. / (sx * sy))), 0, 255).astype(np.uint8)
    if not area:
        upper = src[yi[:, 0]][:, xi[:, 0]], src[yi[:, 0]][:, xi[:, 1]]
        lower = src[yi[:, 1]][:, xi[:, 0]], src[yi[:, 1]][:, xi[:, 1]]
        fx, fy = xw[None, :, 0, None], yw[:, None, 0, None]
        top_row = upper[0] + (upper[1] - upper[0]) * fx
        bottom_row = lower[0] + (lower[1] - lower[0]) * fx
        result = top_row + (bottom_row - top_row) * fy
        return np.clip(np.rint(result), 0, 255).astype(np.uint8)
    def horizontal(rows):
        out = np.zeros((rows.shape[0], out_w, 3), np.float32)
        first = xw[:, 0] != 0
        out[:, first] = rows[:, xi[first, 0] - 1] * xw[first, 0, None]
        for k in range(int((xi[:, 1] - xi[:, 0]).max())):
            take = xi[:, 0] + k < xi[:, 1]
            out[:, take] += rows[:, xi[take, 0] + k] * xw[take, 1, None]
        last = xw[:, 2] != 0
        out[:, last] += rows[:, xi[last, 1]] * xw[last, 2, None]
        return out
    result = np.zeros((out_h, out_w, 3), np.float32)
    first = yw[:, 0] != 0
    result[first] = yw[first, 0, None, None] * horizontal(src[yi[first, 0] - 1])
    for k in range(int((yi[:, 1] - yi[:, 0]).max())):
        take = yi[:, 0] + k < yi[:, 1]
        result[take] += yw[take, 1, None, None] * horizontal(src[yi[take, 0] + k])
    last = yw[:, 2] != 0
    result[last] += yw[last, 2, None, None] * horizontal(src[yi[last, 1]])
    return np.clip(np.rint(result), 0, 255).astype(np.uint8)


def _load_nvrtc():
    for name in ('libnvrtc.so', 'libnvrtc.so.10.2', '/usr/local/cuda/lib64/libnvrtc.so',
                 '/usr/local/cuda/lib64/libnvrtc.so.10.2'):
        try:
            return ct.CDLL(name)
        except OSError:
            continue
    raise OSError('libnvrtc not found; install the CUDA toolkit or run without --gpu-preprocess')


def compile_ptx(source=KERNEL_SOURCE, arch='compute_53'):
    """NVRTC -> PTX text. compute_53 is the Nano's Maxwell GPU."""
    nvrtc = _load_nvrtc()
    program = ct.c_void_p()
    check = lambda result, what: None if result == 0 else (_ for _ in ()).throw(
        RuntimeError('{} failed with NVRTC error {}'.format(what, result)))
    check(nvrtc.nvrtcCreateProgram(ct.byref(program), source.encode(), b'letterbox.cu', 0, None, None),
          'nvrtcCreateProgram')
    try:
        options = (ct.c_char_p * 2)(('--gpu-architecture=' + arch).encode(), b'--fmad=false')
        result = nvrtc.nvrtcCompileProgram(program, 2, options)
        if result:
            size = ct.c_size_t()
            nvrtc.nvrtcGetProgramLogSize(program, ct.byref(size))
            log = ct.create_string_buffer(size.value)
            nvrtc.nvrtcGetProgramLog(program, log)
            raise RuntimeError('NVRTC compile failed: ' + log.value.decode(errors='replace'))
        size = ct.c_size_t()
        check(nvrtc.nvrtcGetPTXSize(program, ct.byref(size)), 'nvrtcGetPTXSize')
        ptx = ct.create_string_buffer(size.value)
        check(nvrtc.nvrtcGetPTX(program, ptx), 'nvrtcGetPTX')
        return ptx.raw
    finally:
        nvrtc.nvrtcDestroyProgram(ct.byref(program))


class GpuLetterbox:
    """Owns the frame/image device buffers and the compiled kernel.

    Create and use it only in the thread whose CUDA context is current (trt_runtime.Engine's).
    Everything runs on the default stream, so it is ordered with TensorRT execute_v2.
    """
    BLOCK = (16, 8)

    def __init__(self, cuda, call):
        self.cuda, self.call = cuda, call
        signatures = {
            'cuModuleLoadData': [ct.POINTER(ct.c_void_p), ct.c_char_p],
            'cuModuleGetFunction': [ct.POINTER(ct.c_void_p), ct.c_void_p, ct.c_char_p],
            'cuModuleUnload': [ct.c_void_p],
            'cuLaunchKernel': [ct.c_void_p, ct.c_uint, ct.c_uint, ct.c_uint, ct.c_uint, ct.c_uint, ct.c_uint,
                               ct.c_uint, ct.c_void_p, ct.POINTER(ct.c_void_p), ct.POINTER(ct.c_void_p)],
            'cuMemsetD32_v2': [ct.c_uint64, ct.c_uint, ct.c_size_t],
            'cuCtxSynchronize': [],
        }
        for name, args in signatures.items():
            function = getattr(cuda, name)
            function.argtypes, function.restype = args, ct.c_int
        self.module, self.function = ct.c_void_p(), ct.c_void_p()
        self.call('cuModuleLoadData', ct.byref(self.module), compile_ptx())
        self.call('cuModuleGetFunction', ct.byref(self.function), self.module, b'letterbox')
        self.frame_pointer, self.frame_bytes = 0, 0
        self.image_pointer, self.image_bytes = 0, 0
        self.pad_word = struct.unpack('<I', struct.pack('<f', np.float32(PAD_VALUE) / np.float32(255.)))[0]
        self.table_cache = {}  # (src_w, src_h, out_w, out_h) -> device pointers; few distinct sizes per run

    def _tables(self, src_w, src_h, out_w, out_h, area):
        key = (src_w, src_h, out_w, out_h)
        if key not in self.table_cache:
            if len(self.table_cache) >= 64:  # ROI crops vary; keep the memory bounded
                self._free_tables()
            pointers = []
            for array in axis_table(src_w, out_w, area) + axis_table(src_h, out_h, area):
                pointer = ct.c_uint64()
                self.call('cuMemAlloc_v2', ct.byref(pointer), array.nbytes)
                pointers.append(pointer.value)
                self.call('cuMemcpyHtoD_v2', pointer.value, array.ctypes.data, array.nbytes)
            self.table_cache[key] = pointers
        return self.table_cache[key]

    def _free_tables(self):
        for pointers in self.table_cache.values():
            for pointer in pointers:
                self.cuda.cuMemFree_v2(pointer)
        self.table_cache = {}

    def _reserve(self, which, nbytes):
        pointer, size = getattr(self, which + '_pointer'), getattr(self, which + '_bytes')
        if nbytes <= size:
            return pointer
        if pointer:
            self.cuda.cuMemFree_v2(pointer)
            setattr(self, which + '_pointer', 0)
        allocated = ct.c_uint64()
        self.call('cuMemAlloc_v2', ct.byref(allocated), nbytes)
        setattr(self, which + '_pointer', allocated.value)
        setattr(self, which + '_bytes', nbytes)
        return allocated.value

    def upload(self, frame):
        if frame.dtype != np.uint8 or frame.ndim != 3 or frame.shape[2] != 3:
            raise ValueError('GPU letterbox expects a uint8 BGR frame')
        frame = np.ascontiguousarray(frame)
        pointer = self._reserve('frame', frame.nbytes)
        self.call('cuMemcpyHtoD_v2', pointer, frame.ctypes.data, frame.nbytes)
        return frame.shape[1], frame.shape[0]

    def launch(self, frame_size, crop, out_size, tensor_pointer=0, tensor_shape=(0, 0), offset=(0, 0),
               image=False):
        """Resample frame[crop] to out_size; write tensor at offset and/or the uint8 image."""
        frame_width, _ = frame_size
        x1, y1, x2, y2 = crop
        src_w, src_h = x2 - x1, y2 - y1
        out_w, out_h = out_size
        area = uses_area((src_w, src_h), out_size)
        tables = self._tables(src_w, src_h, out_w, out_h, area)
        image_pointer = self._reserve('image', out_w * out_h * 3) if image else 0
        values = [ct.c_uint64(self.frame_pointer), ct.c_int(frame_width * 3), ct.c_int(x1), ct.c_int(y1),
                  ct.c_int(out_w), ct.c_int(out_h), ct.c_int(int(area))]
        values += [ct.c_uint64(p) for p in tables]
        values += [ct.c_uint64(tensor_pointer), ct.c_int(tensor_shape[1]), ct.c_int(tensor_shape[0]),
                  ct.c_int(offset[0]), ct.c_int(offset[1]), ct.c_uint64(image_pointer)]
        params = (ct.c_void_p * len(values))(*[ct.cast(ct.byref(v), ct.c_void_p) for v in values])
        bx, by = self.BLOCK
        self.call('cuLaunchKernel', self.function, (out_w + bx - 1) // bx, (out_h + by - 1) // by, 1,
                  bx, by, 1, 0, None, params, None)
        if not image:
            return None
        result = np.empty((out_h, out_w, 3), np.uint8)
        self.call('cuMemcpyDtoH_v2', result.ctypes.data, image_pointer, result.nbytes)  # waits for the kernel
        return result

    def fill_padding(self, tensor_pointer, tensor_shape):
        height, width = tensor_shape
        self.call('cuMemsetD32_v2', tensor_pointer, self.pad_word, 3 * height * width)

    def letterbox(self, frame, crop, input_shape, tensor_pointer, tracker_image=True, tracker_shape=None):
        """Upload frame; write the letterboxed frame[crop] into tensor_pointer.

        Returns (tracker image of the full frame or None, detector size, transform) with the same
        geometry as realtime.prepare_frame / fit_frame. The tracker image is the full frame fitted to
        tracker_shape (default input_shape), so a crop engine keeps the main engine's tracker geometry.
        """
        frame_size = self.upload(frame)
        width, height = frame_size
        x1, y1, x2, y2 = crop
        region = fit_size(x2 - x1, y2 - y1, input_shape)
        left, top = letterbox_offsets(region, input_shape)
        tracker_size = fit_size(width, height, tracker_shape or input_shape)
        shared = (x1, y1, x2, y2) == (0, 0, width, height) and tracker_size == region
        if region != (input_shape[1], input_shape[0]):
            self.fill_padding(tensor_pointer, input_shape)
        image = self.launch(frame_size, crop, region, tensor_pointer, input_shape, (left, top),
                            image=tracker_image and shared)
        if tracker_image and not shared:
            image = self.launch(frame_size, (0, 0, width, height), tracker_size, image=True)
        return image, region, (1., left, top)

    def close(self):
        self._free_tables()
        for which in ('frame', 'image'):
            pointer = getattr(self, which + '_pointer')
            if pointer:
                self.cuda.cuMemFree_v2(pointer)
                setattr(self, which + '_pointer', 0)
        if self.module.value:
            self.cuda.cuModuleUnload(self.module)
            self.module = ct.c_void_p()
