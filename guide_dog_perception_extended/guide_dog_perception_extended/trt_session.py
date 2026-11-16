"""
TensorRT engines behind ONNX Runtime's session interface, to run on the GPU.

vision.py's models (our YOLOv8n code, and InsightFace's SCRFD and ArcFace
classes) use an ONNX Runtime InferenceSession: get_inputs(), get_outputs()
and run(output_names, feeds). TrtSession offers the same calls on engines
prebuilt by build_trt_engines.sh, so those classes run unchanged.

GPU memory and copies go through the CUDA runtime library (libcudart) with
ctypes: JetPack installs TensorRT's Python bindings, but not pycuda or
cuda-python, and the few calls needed do not justify another package.

An engine has fixed input shapes. SCRFD runs at two sizes (a whole frame, a
head region), so a session holds one engine per input shape. A shape without
an engine, or a GPU error, falls back to the CPU session for that call.
"""

import ctypes
import glob
import os

import numpy as np
import onnx
import tensorrt as trt

DEFAULT_ENGINE_DIR = '~/.cache/guide_dog_trt'
_H2D, _D2H = 1, 2  # cudaMemcpyKind
# TensorRT's types as numpy's. Not trt.nptype(): TensorRT 8.5's uses np.bool,
# which the numpy in ~/.local (1.24 or later) no longer has
_DTYPES = {trt.DataType.FLOAT: np.float32, trt.DataType.HALF: np.float16,
           trt.DataType.INT32: np.int32, trt.DataType.INT8: np.int8,
           trt.DataType.BOOL: np.bool_}


def engine_dir(root=DEFAULT_ENGINE_DIR):
    """Where build_trt_engines.sh puts the engines for this TensorRT version."""
    return os.path.join(os.path.expanduser(root), 'trt' + trt.__version__)


def find_engines(directory, onnx_path):
    """Engines built from onnx_path (<model>_<H>x<W>_<fp16|fp32>.engine)."""
    stem = os.path.splitext(os.path.basename(onnx_path))[0]
    return sorted(glob.glob(os.path.join(directory, stem + '_*x*_fp*.engine')))


class _Cuda:
    """The few CUDA runtime calls needed, through ctypes."""

    def __init__(self):
        lib = None
        for name in ('libcudart.so', 'libcudart.so.11.0', '/usr/local/cuda/lib64/libcudart.so'):
            try:
                lib = ctypes.CDLL(name)
                break
            except OSError:
                continue
        if lib is None:
            raise OSError('the CUDA runtime (libcudart) was not found')
        lib.cudaMalloc.argtypes = [ctypes.POINTER(ctypes.c_void_p), ctypes.c_size_t]
        lib.cudaFree.argtypes = [ctypes.c_void_p]
        lib.cudaMemcpy.argtypes = [ctypes.c_void_p, ctypes.c_void_p, ctypes.c_size_t, ctypes.c_int]
        lib.cudaGetErrorString.argtypes = [ctypes.c_int]
        lib.cudaGetErrorString.restype = ctypes.c_char_p
        self.lib = lib

    def _check(self, code, what):
        if code != 0:
            raise RuntimeError(f'{what}: {self.lib.cudaGetErrorString(code).decode()}')

    def malloc(self, nbytes):
        ptr = ctypes.c_void_p()
        self._check(self.lib.cudaMalloc(ctypes.byref(ptr), nbytes), 'cudaMalloc')
        return ptr

    def free(self, ptr):
        self.lib.cudaFree(ptr)

    def to_gpu(self, ptr, array):
        self._check(self.lib.cudaMemcpy(ptr, array.ctypes.data, array.nbytes, _H2D),
                    'copy to the GPU')

    def from_gpu(self, array, ptr):
        self._check(self.lib.cudaMemcpy(array.ctypes.data, ptr, array.nbytes, _D2H),
                    'copy from the GPU')


class _Engine:
    """One engine: its execution context and a GPU buffer per input and output."""

    def __init__(self, runtime, cuda, path):
        with open(path, 'rb') as f:
            self.engine = runtime.deserialize_cuda_engine(f.read())
        if self.engine is None:
            raise RuntimeError(f'cannot load {path} (built with another TensorRT or GPU?)')
        self.context = self.engine.create_execution_context()
        self.cuda = cuda
        n = self.engine.num_bindings
        # Inputs first: dynamic dimensions (SCRFD, ArcFace) were built with
        # min = opt = max, so the profile's shape is the only one
        for i in range(n):
            if self.engine.binding_is_input(i) and -1 in tuple(self.engine.get_binding_shape(i)):
                self.context.set_binding_shape(i, tuple(self.engine.get_profile_shape(0, i)[1]))
        self.inputs, self.outputs = {}, {}  # name -> (index, shape, dtype)
        self.ptrs = []
        for i in range(n):
            shape = tuple(self.context.get_binding_shape(i))
            dtype = np.dtype(_DTYPES[self.engine.get_binding_dtype(i)])
            self.ptrs.append(cuda.malloc(int(np.prod(shape)) * dtype.itemsize))
            side = self.inputs if self.engine.binding_is_input(i) else self.outputs
            side[self.engine.get_binding_name(i)] = (i, shape, dtype)
        if len(self.inputs) != 1:
            raise RuntimeError(f'{path}: {len(self.inputs)} inputs, expected 1')
        self.input_shape = next(iter(self.inputs.values()))[1]
        self.bindings = [p.value for p in self.ptrs]

    def run(self, feeds, names):
        for name, (i, shape, dtype) in self.inputs.items():
            array = np.ascontiguousarray(feeds[name], dtype=dtype)
            self.cuda.to_gpu(self.ptrs[i], array)
        if not self.context.execute_v2(self.bindings):
            raise RuntimeError('TensorRT could not run the engine')
        outputs = []
        for name in names:
            i, shape, dtype = self.outputs[name]
            array = np.empty(shape, dtype)
            self.cuda.from_gpu(array, self.ptrs[i])
            outputs.append(array)
        return outputs

    def free(self):
        for ptr in self.ptrs:
            self.cuda.free(ptr)
        self.ptrs = []


class _Arg:
    """What get_inputs() and get_outputs() return, like onnxruntime.NodeArg."""

    def __init__(self, name, shape):
        self.name = name
        self.shape = shape
        self.type = 'tensor(float)'


def _graph_args(values):
    # Dimensions as ONNX Runtime reports them: a number, or a name ('?', 'None')
    args = []
    for value in values:
        shape = [d.dim_value if d.HasField('dim_value') else (d.dim_param or '?')
                 for d in value.type.tensor_type.shape.dim]
        args.append(_Arg(value.name, shape))
    return args


class TrtSession:
    """ONNX Runtime's session calls, run by the TensorRT engines built from one model."""

    def __init__(self, onnx_path, engine_paths, fallback, log=None):
        """
        Load the engines for onnx_path (one per input shape).

        fallback: a function that makes the CPU session, used (made once,
        when first needed) for an input shape without an engine, or after a
        GPU error. log: a function taking a message, told when that happens.
        """
        if not engine_paths:
            raise FileNotFoundError(f'no TensorRT engine for {os.path.basename(onnx_path)}')
        # Names and shapes as ONNX Runtime would report them; the output order
        # matters (SCRFD reads its outputs by position)
        graph = onnx.load(onnx_path).graph
        weights = {w.name for w in graph.initializer}
        self._inputs = _graph_args([v for v in graph.input if v.name not in weights])
        self._outputs = _graph_args(graph.output)
        del graph
        self._name = os.path.basename(onnx_path)
        self._fallback_maker = fallback
        self._fallback = None
        self._gpu_failed = False
        self._log = log or (lambda message: None)
        self._cuda = _Cuda()
        self._runtime = trt.Runtime(trt.Logger(trt.Logger.WARNING))
        self._engines = {}
        for path in engine_paths:
            engine = _Engine(self._runtime, self._cuda, path)
            self._engines[engine.input_shape] = engine
        self.engine_files = [os.path.basename(p) for p in engine_paths]

    def get_inputs(self):
        return self._inputs

    def get_outputs(self):
        return self._outputs

    def set_providers(self, *args, **kwargs):
        """Ignored: the GPU is the point (InsightFace's prepare() may call it)."""

    def describe(self):
        if self._gpu_failed:
            return 'CPU (the GPU failed)'
        shapes = ', '.join('x'.join(str(d) for d in s[2:]) for s in sorted(self._engines))
        return f'GPU (TensorRT {trt.__version__}, {shapes})'

    def run(self, output_names, feeds):
        names = output_names or [o.name for o in self._outputs]
        shape = tuple(np.shape(feeds[self._inputs[0].name]))
        engine = self._engines.get(shape)
        if engine is not None and not self._gpu_failed:
            try:
                return engine.run(feeds, names)
            except RuntimeError as e:
                self._gpu_failed = True
                self._log(f'{self._name}: GPU error ({e}); running on the CPU from now on')
        elif engine is None and self._fallback is None:
            self._log(f'{self._name}: no engine for input {shape}; that size runs on the CPU')
        if self._fallback is None:
            self._fallback = self._fallback_maker()
        return self._fallback.run(output_names, feeds)

    def close(self):
        for engine in self._engines.values():
            engine.free()
        self._engines = {}
