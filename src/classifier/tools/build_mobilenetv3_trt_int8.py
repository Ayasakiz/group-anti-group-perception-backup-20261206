#!/usr/bin/env python3
"""Export the classifier MobileNetV3-Small to ONNX and build a TensorRT INT8 engine.

Calibration uses the same preprocessing as src/classifier/predict.py:
BGR image -> RGB -> resize to 64x64 -> ToTensor -> ImageNet normalization.
"""

import argparse
import ctypes
import ctypes.util
import random
import struct
from pathlib import Path

import cv2
import numpy as np
import torch
import torchvision


IMAGE_SUFFIXES = {".bmp", ".jpg", ".jpeg", ".png", ".tif", ".tiff", ".webp"}
IMAGENET_MEAN = np.array((0.485, 0.456, 0.406), dtype=np.float32).reshape(3, 1, 1)
IMAGENET_STD = np.array((0.229, 0.224, 0.225), dtype=np.float32).reshape(3, 1, 1)


def find_images(path):
    root = Path(path).expanduser()
    if not root.exists():
        raise FileNotFoundError(f"Calibration path does not exist: {root}")

    images = [
        file
        for file in root.rglob("*")
        if file.is_file() and file.suffix.lower() in IMAGE_SUFFIXES
    ]
    return sorted(images)


def preprocess_image(path, img_size):
    image = cv2.imread(str(path), cv2.IMREAD_COLOR)
    if image is None:
        raise ValueError(f"Failed to read image: {path}")

    image = cv2.cvtColor(image, cv2.COLOR_BGR2RGB)
    image = cv2.resize(image, (img_size, img_size), interpolation=cv2.INTER_LINEAR)
    image = image.transpose(2, 0, 1).astype(np.float32) / 255.0
    image = (image - IMAGENET_MEAN) / IMAGENET_STD
    return np.ascontiguousarray(image, dtype=np.float32)


def load_model(checkpoint_path):
    checkpoint = torch.load(checkpoint_path, map_location="cpu")
    model = torchvision.models.mobilenet_v3_small(num_classes=2)
    model.load_state_dict(checkpoint["model_state_dict"])
    model.eval()
    return model, checkpoint


def export_onnx(checkpoint_path, onnx_path, img_size, batch_size, opset):
    model, checkpoint = load_model(checkpoint_path)
    dummy = torch.randn(batch_size, 3, img_size, img_size)

    onnx_path = Path(onnx_path)
    onnx_path.parent.mkdir(parents=True, exist_ok=True)
    torch.onnx.export(
        model,
        dummy,
        str(onnx_path),
        input_names=["images"],
        output_names=["logits"],
        opset_version=opset,
        do_constant_folding=True,
    )

    import onnx

    onnx_model = onnx.load(str(onnx_path))
    onnx.checker.check_model(onnx_model)
    print(f"Exported ONNX: {onnx_path}")
    print(f"class_to_idx: {checkpoint.get('class_to_idx')}")


def trt_hex_float(value):
    return struct.pack(">f", np.float32(value)).hex()


def sanitize_calibration_cache(cache, epsilon):
    if epsilon <= 0:
        return cache, 0

    text = cache.decode("utf-8")
    lines = text.splitlines()
    epsilon_hex = trt_hex_float(epsilon)
    changed = 0

    for index in range(1, len(lines)):
        line = lines[index]
        if ":" not in line:
            continue
        name, value = line.rsplit(":", 1)
        if value.strip() not in {"0", "00000000"}:
            continue
        lines[index] = f"{name}: {epsilon_hex}"
        changed += 1

    trailing_newline = "\n" if text.endswith("\n") else ""
    return ("\n".join(lines) + trailing_newline).encode("utf-8"), changed


class CudaRuntime:
    cudaMemcpyHostToDevice = 1

    def __init__(self):
        library = ctypes.util.find_library("cudart") or "libcudart.so"
        self.lib = ctypes.CDLL(library)

        self.lib.cudaGetErrorString.argtypes = [ctypes.c_int]
        self.lib.cudaGetErrorString.restype = ctypes.c_char_p
        self.lib.cudaMalloc.argtypes = [ctypes.POINTER(ctypes.c_void_p), ctypes.c_size_t]
        self.lib.cudaMalloc.restype = ctypes.c_int
        self.lib.cudaMemcpy.argtypes = [
            ctypes.c_void_p,
            ctypes.c_void_p,
            ctypes.c_size_t,
            ctypes.c_int,
        ]
        self.lib.cudaMemcpy.restype = ctypes.c_int
        self.lib.cudaFree.argtypes = [ctypes.c_void_p]
        self.lib.cudaFree.restype = ctypes.c_int

    def check(self, code):
        if code == 0:
            return
        message = self.lib.cudaGetErrorString(code)
        text = message.decode("utf-8", errors="replace") if message else "unknown"
        raise RuntimeError(f"CUDA Runtime error {code}: {text}")

    def malloc(self, nbytes):
        pointer = ctypes.c_void_p()
        self.check(self.lib.cudaMalloc(ctypes.byref(pointer), int(nbytes)))
        return pointer

    def memcpy_htod(self, dst, src):
        host = np.ascontiguousarray(src)
        src_ptr = ctypes.c_void_p(host.ctypes.data)
        self.check(
            self.lib.cudaMemcpy(
                dst, src_ptr, int(host.nbytes), self.cudaMemcpyHostToDevice
            )
        )

    def free(self, pointer):
        if pointer:
            self.check(self.lib.cudaFree(pointer))


class ImageEntropyCalibrator:
    def __new__(cls, *args, **kwargs):
        import tensorrt as trt

        class _Calibrator(trt.IInt8EntropyCalibrator2):
            def __init__(
                self,
                image_paths,
                input_shape,
                cache_file,
                img_size,
                batch_size,
                cache_zero_range_epsilon,
            ):
                super().__init__()
                self.image_paths = list(image_paths)
                self.input_shape = tuple(input_shape)
                self.cache_file = Path(cache_file)
                self.img_size = img_size
                self.batch_size = batch_size
                self.cache_zero_range_epsilon = cache_zero_range_epsilon
                self.index = 0

                if len(self.input_shape) != 4:
                    raise ValueError(f"Expected NCHW input shape, got {self.input_shape}")
                network_batch, channels, height, width = self.input_shape
                if network_batch != batch_size:
                    raise ValueError(
                        "Calibration --batch-size must match the ONNX batch "
                        f"dimension: {network_batch}"
                    )
                if channels != 3:
                    raise ValueError(f"Expected 3 input channels, got {channels}")
                if height != img_size or width != img_size:
                    raise ValueError(
                        f"Expected {img_size}x{img_size} input, got {height}x{width}"
                    )

                self.cuda = CudaRuntime()
                self.host_batch = np.empty(self.input_shape, dtype=np.float32)
                self.device_input = self.cuda.malloc(self.host_batch.nbytes)

            def __del__(self):
                try:
                    self.cuda.free(self.device_input)
                except Exception:
                    pass

            def get_batch_size(self):
                return self.batch_size

            def get_batch(self, names):
                if self.index >= len(self.image_paths):
                    return None

                batch_paths = self.image_paths[self.index : self.index + self.batch_size]
                if len(batch_paths) < self.batch_size:
                    return None

                for i, image_path in enumerate(batch_paths):
                    self.host_batch[i] = preprocess_image(image_path, self.img_size)

                self.index += self.batch_size
                self.cuda.memcpy_htod(self.device_input, self.host_batch)
                print(
                    f"Calibrating batch {self.index // self.batch_size}/"
                    f"{len(self.image_paths) // self.batch_size}",
                    flush=True,
                )
                return [int(self.device_input.value)]

            def read_calibration_cache(self):
                if self.cache_file.exists():
                    print(f"Using calibration cache: {self.cache_file}")
                    cache = self.cache_file.read_bytes()
                    cache, changed = sanitize_calibration_cache(
                        cache, self.cache_zero_range_epsilon
                    )
                    if changed:
                        self.cache_file.write_bytes(cache)
                        print(
                            f"Sanitized {changed} zero dynamic range(s) in "
                            f"{self.cache_file}"
                        )
                    return cache
                return None

            def write_calibration_cache(self, cache):
                self.cache_file.parent.mkdir(parents=True, exist_ok=True)
                cache, changed = sanitize_calibration_cache(
                    cache, self.cache_zero_range_epsilon
                )
                self.cache_file.write_bytes(cache)
                print(f"Wrote calibration cache: {self.cache_file}")
                if changed:
                    print(
                        f"Sanitized {changed} zero dynamic range(s) in "
                        f"{self.cache_file}"
                    )

        return _Calibrator(*args, **kwargs)


def set_workspace(config, workspace_mib):
    import tensorrt as trt

    bytes_size = int(workspace_mib) << 20
    if hasattr(config, "set_memory_pool_limit"):
        config.set_memory_pool_limit(trt.MemoryPoolType.WORKSPACE, bytes_size)
    else:
        config.max_workspace_size = bytes_size


def constrain_layers_to_fp16(network, patterns):
    import tensorrt as trt

    patterns = [pattern for pattern in patterns if pattern]
    if not patterns:
        return 0

    constrained = 0
    for index in range(network.num_layers):
        layer = network.get_layer(index)
        name = layer.name or ""
        if not any(pattern in name for pattern in patterns):
            continue

        layer.precision = trt.float16
        for output_index in range(layer.num_outputs):
            output = layer.get_output(output_index)
            if output is not None and output.dtype in (trt.float32, trt.float16):
                layer.set_output_type(output_index, trt.float16)
        constrained += 1
    return constrained


def build_engine(args):
    import tensorrt as trt

    onnx_path = Path(args.onnx)
    if not onnx_path.exists():
        raise FileNotFoundError(f"ONNX file does not exist: {onnx_path}")

    logger = trt.Logger(trt.Logger.INFO)
    explicit_batch = 1 << int(trt.NetworkDefinitionCreationFlag.EXPLICIT_BATCH)
    builder = trt.Builder(logger)
    network = builder.create_network(explicit_batch)
    parser = trt.OnnxParser(network, logger)

    print(f"Parsing ONNX: {onnx_path}")
    if not parser.parse(onnx_path.read_bytes()):
        for index in range(parser.num_errors):
            print(parser.get_error(index))
        raise RuntimeError("Failed to parse ONNX")

    if network.num_inputs != 1:
        raise RuntimeError(f"Expected one input, got {network.num_inputs}")
    input_tensor = network.get_input(0)
    input_shape = tuple(input_tensor.shape)
    print(f"Network input: {input_tensor.name} {input_shape}")
    print(f"Network outputs: {[network.get_output(i).name for i in range(network.num_outputs)]}")

    if any(dim < 0 for dim in input_shape):
        raise RuntimeError("This script exports a static ONNX input; dynamic input is unsupported.")

    if not builder.platform_has_fast_int8:
        raise RuntimeError("This platform does not report fast INT8 support.")

    images = find_images(args.calib_dir)
    if not images:
        raise RuntimeError(f"No calibration images found under {args.calib_dir}")
    random.Random(args.seed).shuffle(images)

    usable_count = min(args.calib_count, len(images))
    usable_count -= usable_count % args.batch_size
    if usable_count <= 0:
        raise RuntimeError(
            f"Need at least {args.batch_size} calibration images, found {len(images)}"
        )
    images = images[:usable_count]
    print(f"Using {len(images)} calibration images from {args.calib_dir}")

    fp16_patterns = [
        pattern.strip() for pattern in args.fp16_layer_patterns.split(",") if pattern.strip()
    ]
    fp16_layer_count = constrain_layers_to_fp16(network, fp16_patterns)
    if fp16_layer_count:
        print(
            f"Constrained {fp16_layer_count} layer(s) to FP16 using patterns: "
            f"{fp16_patterns}"
        )

    config = builder.create_builder_config()
    set_workspace(config, args.workspace)
    config.set_flag(trt.BuilderFlag.INT8)
    if not args.no_fp16 and builder.platform_has_fast_fp16:
        config.set_flag(trt.BuilderFlag.FP16)
    if fp16_layer_count:
        if args.precision_constraints == "obey":
            config.set_flag(trt.BuilderFlag.OBEY_PRECISION_CONSTRAINTS)
        else:
            config.set_flag(trt.BuilderFlag.PREFER_PRECISION_CONSTRAINTS)
    config.int8_calibrator = ImageEntropyCalibrator(
        images,
        input_shape,
        args.cache,
        args.img_size,
        args.batch_size,
        args.cache_zero_range_epsilon,
    )

    print("Building TensorRT INT8 engine. This can take several minutes...")
    engine_bytes = builder.build_serialized_network(network, config)
    if engine_bytes is None:
        raise RuntimeError("TensorRT failed to build the INT8 engine")

    engine_path = Path(args.engine)
    engine_path.parent.mkdir(parents=True, exist_ok=True)
    engine_path.write_bytes(engine_bytes)
    print(f"Saved engine: {engine_path}")


def parse_args():
    parser = argparse.ArgumentParser()
    parser.add_argument(
        "--checkpoint",
        default="/home/ubuntu/catkin_ws/src/classifier/mobilenetv3_small_pure.pt",
        help="Input MobileNetV3-Small checkpoint.",
    )
    parser.add_argument(
        "--calib-dir",
        default="/home/ubuntu/Downloads/ours_baji",
        help="Calibration image root. Labels are not used.",
    )
    parser.add_argument(
        "--onnx",
        default="/home/ubuntu/catkin_ws/src/classifier/mobilenetv3_small_pure.onnx",
        help="Output ONNX path.",
    )
    parser.add_argument(
        "--engine",
        default="/home/ubuntu/catkin_ws/src/classifier/mobilenetv3_small_int8.engine",
        help="Output TensorRT engine path.",
    )
    parser.add_argument(
        "--cache",
        default="/home/ubuntu/catkin_ws/src/classifier/mobilenetv3_small_int8.cache",
        help="Output INT8 calibration cache path.",
    )
    parser.add_argument("--img-size", type=int, default=64)
    parser.add_argument("--batch-size", type=int, default=1)
    parser.add_argument("--calib-count", type=int, default=599)
    parser.add_argument("--workspace", type=int, default=1024, help="TensorRT workspace MiB.")
    parser.add_argument("--opset", type=int, default=13)
    parser.add_argument("--seed", type=int, default=0)
    parser.add_argument("--export-only", action="store_true")
    parser.add_argument("--build-only", action="store_true")
    parser.add_argument("--no-fp16", action="store_true", help="Disable FP16 fallback.")
    parser.add_argument(
        "--fp16-layer-patterns",
        default="",
        help=(
            "Comma-separated TensorRT layer-name substrings constrained to FP16. "
            "Leave empty to let TensorRT choose INT8/FP16 tactics."
        ),
    )
    parser.add_argument(
        "--precision-constraints",
        choices=("prefer", "obey"),
        default="prefer",
        help="How TensorRT should handle per-layer precision constraints.",
    )
    parser.add_argument(
        "--cache-zero-range-epsilon",
        type=float,
        default=1e-8,
        help=(
            "Replace zero dynamic ranges in TensorRT calibration cache with this "
            "small positive value. Use 0 to disable."
        ),
    )
    parser.add_argument(
        "--no-sanitize-retry",
        action="store_true",
        help="Do not retry once after a failed build writes a sanitized calibration cache.",
    )
    return parser.parse_args()


def main():
    args = parse_args()
    if not args.build_only:
        export_onnx(args.checkpoint, args.onnx, args.img_size, args.batch_size, args.opset)
    if not args.export_only:
        try:
            build_engine(args)
        except RuntimeError:
            if (
                args.no_sanitize_retry
                or args.cache_zero_range_epsilon <= 0
                or not Path(args.cache).exists()
            ):
                raise
            print(
                "Initial TensorRT build failed; retrying once with sanitized "
                f"calibration cache: {args.cache}",
                flush=True,
            )
            build_engine(args)


if __name__ == "__main__":
    main()
