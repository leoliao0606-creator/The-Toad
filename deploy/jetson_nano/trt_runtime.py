"""Synchronous TensorRT 8.2 runner using the CUDA driver, without PyCUDA."""
import ctypes as ct
from pathlib import Path
import numpy as np


class Engine:
    """share=another Engine: use its CUDA context (a second engine in the same thread, e.g. the crop
    detector); that engine must stay open longer and owns the context."""
    def __init__(self, path, share=None):
        import tensorrt as trt
        self.cuda = ct.CDLL('libcuda.so.1')
        signatures = {
            'cuInit': [ct.c_uint], 'cuDeviceGet': [ct.POINTER(ct.c_int), ct.c_int],
            'cuCtxCreate_v2': [ct.POINTER(ct.c_void_p), ct.c_uint, ct.c_int],
            'cuCtxDestroy_v2': [ct.c_void_p],
            'cuMemAlloc_v2': [ct.POINTER(ct.c_uint64), ct.c_size_t],
            'cuMemFree_v2': [ct.c_uint64],
            'cuMemcpyHtoD_v2': [ct.c_uint64, ct.c_void_p, ct.c_size_t],
            'cuMemcpyDtoH_v2': [ct.c_void_p, ct.c_uint64, ct.c_size_t],
        }
        for name, args in signatures.items():
            function = getattr(self.cuda, name)
            function.argtypes, function.restype = args, ct.c_int
        self.context = ct.c_void_p()
        self.pointers = []
        self.letterbox = None
        self.owns_context = share is None
        if share is not None:
            self.context = share.context  # already current in this thread
        else:
            self.call('cuInit', 0)
            device = ct.c_int()
            self.call('cuDeviceGet', ct.byref(device), 0)
            self.call('cuCtxCreate_v2', ct.byref(self.context), 0, device.value)
        try:
            self.logger = trt.Logger(trt.Logger.WARNING)
            trt.init_libnvinfer_plugins(self.logger, '')
            self.runtime = trt.Runtime(self.logger)
            self.engine = self.runtime.deserialize_cuda_engine(Path(path).read_bytes())
            if self.engine is None:
                raise RuntimeError('Cannot deserialize engine; build it on this Nano')
            self.execution = self.engine.create_execution_context()
            if self.execution is None:
                raise RuntimeError('Cannot allocate TensorRT execution context')
            if self.engine.num_bindings != 2:
                raise ValueError('Expected exactly one input and one output')
            self.host = []
            for i in range(self.engine.num_bindings):
                shape = tuple(self.engine.get_binding_shape(i))
                is_input = self.engine.binding_is_input(i)
                if len(shape) not in (3,4) or any(x <= 0 for x in shape) or shape[0] != 1:
                    raise ValueError('Unexpected engine binding shape: ' + str(shape))
                if (is_input and (len(shape) != 4 or shape[1] != 3 or shape[2] % 32 or shape[3] % 32)):
                    raise ValueError('Expected a static RGB input with stride-32 dimensions')
                if not is_input and (len(shape) != 3 or shape[1] != 84):
                    raise ValueError('Expected raw COCO output')
                # Avoid old TensorRT trt.nptype reliance on removed numpy aliases.
                dtype = {trt.float32: np.float32, trt.float16: np.float16}[self.engine.get_binding_dtype(i)]
                host = np.empty(shape, dtype=dtype)
                pointer = ct.c_uint64()
                self.call('cuMemAlloc_v2', ct.byref(pointer), host.nbytes)
                self.host.append(host)
                self.pointers.append(pointer.value)
            self.input_index = next(i for i in range(2) if self.engine.binding_is_input(i))
            self.output_index = 1 - self.input_index
            self.input_shape = self.host[self.input_index].shape[2:]
            self.imgsz = max(self.input_shape)
            anchors = sum((self.input_shape[0] // stride)*(self.input_shape[1] // stride) for stride in (8,16,32))
            if self.host[self.output_index].shape[2] != anchors:
                raise ValueError('Output anchor count does not match input size')
        except Exception:
            self.close()
            raise

    def call(self, name, *args):
        result = getattr(self.cuda, name)(*args)
        if result:
            raise RuntimeError('{} failed with CUDA error {}'.format(name, result))

    def infer(self, tensor):
        i = self.input_index
        np.copyto(self.host[i], tensor)
        self.call('cuMemcpyHtoD_v2', self.pointers[i], self.host[i].ctypes.data, self.host[i].nbytes)
        return self._execute()

    def _execute(self):
        o = self.output_index
        if not self.execution.execute_v2(self.pointers):
            raise RuntimeError('TensorRT inference failed')
        self.call('cuMemcpyDtoH_v2', self.host[o].ctypes.data, self.pointers[o], self.host[o].nbytes)
        return self.host[o].astype(np.float32, copy=True)

    def infer_frame(self, frame, crop, tracker_image=True, tracker_shape=None):
        """Letterbox frame[crop] on the GPU into the input binding, then infer.

        Returns (raw output, tracker image of the full frame or None, detector size, transform);
        the geometry matches realtime.prepare_frame. The tracker image is fitted to tracker_shape
        (default: this engine's input). The kernel is compiled on first use.
        """
        if self.letterbox is None:
            if self.host[self.input_index].dtype != np.float32:
                raise ValueError('GPU preprocessing needs a float32 input binding')
            from gpu_preprocess import GpuLetterbox
            self.letterbox = GpuLetterbox(self.cuda, self.call)
        image, size, transform = self.letterbox.letterbox(
            frame, crop, self.input_shape, self.pointers[self.input_index], tracker_image, tracker_shape)
        return self._execute(), image, size, transform

    def close(self):
        # Release TensorRT allocations while the CUDA context is still current.
        if getattr(self, 'letterbox', None) is not None:
            self.letterbox.close()
            self.letterbox = None
        self.execution = self.engine = self.runtime = None
        for pointer in self.pointers:
            self.cuda.cuMemFree_v2(pointer)
        self.pointers = []
        if self.context.value and getattr(self, 'owns_context', True):
            self.cuda.cuCtxDestroy_v2(self.context)
        self.context = ct.c_void_p()
