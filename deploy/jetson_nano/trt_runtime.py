"""Synchronous TensorRT 8.2 runner using the CUDA driver, without PyCUDA."""
import ctypes as ct
from pathlib import Path
import numpy as np


class Engine:
    def __init__(self, path):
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
        i, o = self.input_index, self.output_index
        np.copyto(self.host[i], tensor)
        self.call('cuMemcpyHtoD_v2', self.pointers[i], self.host[i].ctypes.data, self.host[i].nbytes)
        if not self.execution.execute_v2(self.pointers):
            raise RuntimeError('TensorRT inference failed')
        self.call('cuMemcpyDtoH_v2', self.host[o].ctypes.data, self.pointers[o], self.host[o].nbytes)
        return self.host[o].astype(np.float32, copy=True)

    def close(self):
        # Release TensorRT allocations while the CUDA context is still current.
        self.execution = self.engine = self.runtime = None
        for pointer in self.pointers:
            self.cuda.cuMemFree_v2(pointer)
        self.pointers = []
        if self.context.value:
            self.cuda.cuCtxDestroy_v2(self.context)
            self.context = ct.c_void_p()
