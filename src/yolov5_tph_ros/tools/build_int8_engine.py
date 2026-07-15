#!/usr/bin/env python3
"""Build a TensorRT INT8 engine from a YOLOv5 ONNX model.

The calibration path can be either a directory of images or a dataset root
containing train/images, valid/images, or val/images.
"""

import argparse
import random
from pathlib import Path

import cv2
import numpy as np
import pycuda.autoinit  # noqa: F401  # Creates a CUDA context for calibration.
import pycuda.driver as cuda
import tensorrt as trt


IMAGE_SUFFIXES = {".bmp", ".jpg", ".jpeg", ".png", ".tif", ".tiff", ".webp"}


def find_images(path):
    path = Path(path).expanduser()
    if not path.exists():
        raise FileNotFoundError(f"Calibration path does not exist: {path}")

    search_roots = [path]
    for child in ("train/images", "valid/images", "val/images", "images"):
        candidate = path / child
        if candidate.is_dir():
            search_roots.insert(0, candidate)

    images = []
    seen = set()
    for root in search_roots:
        for file in root.rglob("*"):
            if file.is_file() and file.suffix.lower() in IMAGE_SUFFIXES:
                resolved = file.resolve()
                if resolved not in seen:
                    seen.add(resolved)
                    images.append(file)
    return sorted(images)


def letterbox(image, new_shape=(640, 640), color=(114, 114, 114)):
    shape = image.shape[:2]  # height, width
    ratio = min(new_shape[0] / shape[0], new_shape[1] / shape[1])
    new_unpad = (int(round(shape[1] * ratio)), int(round(shape[0] * ratio)))
    dw = new_shape[1] - new_unpad[0]
    dh = new_shape[0] - new_unpad[1]
    dw /= 2
    dh /= 2

    if shape[::-1] != new_unpad:
        image = cv2.resize(image, new_unpad, interpolation=cv2.INTER_LINEAR)

    top = int(round(dh - 0.1))
    bottom = int(round(dh + 0.1))
    left = int(round(dw - 0.1))
    right = int(round(dw + 0.1))
    return cv2.copyMakeBorder(
        image, top, bottom, left, right, cv2.BORDER_CONSTANT, value=color
    )


def preprocess_image(path, input_hw):
    image = cv2.imread(str(path))
    if image is None:
        raise ValueError(f"Failed to read image: {path}")

    image = letterbox(image, input_hw)
    image = cv2.cvtColor(image, cv2.COLOR_BGR2RGB)
    image = image.transpose(2, 0, 1)
    image = np.ascontiguousarray(image, dtype=np.float32) / 255.0
    return image


class ImageEntropyCalibrator(trt.IInt8EntropyCalibrator2):
    def __init__(self, image_paths, input_shape, cache_file, batch_size=8):
        super().__init__()
        self.image_paths = image_paths
        self.input_shape = tuple(input_shape)
        self.cache_file = Path(cache_file)
        self.batch_size = batch_size
        self.index = 0

        if len(self.input_shape) != 4:
            raise ValueError(f"Expected NCHW input shape, got {self.input_shape}")
        network_batch, channels, height, width = self.input_shape
        if network_batch != batch_size:
            raise ValueError(
                "For this explicit-batch ONNX model, calibration --batch-size "
                f"must match the network batch dimension: {network_batch}"
            )
        if channels != 3:
            raise ValueError(f"Expected 3 input channels, got {channels}")

        self.input_hw = (height, width)
        self.host_batch = np.empty(self.input_shape, dtype=np.float32)
        self.device_input = cuda.mem_alloc(self.host_batch.nbytes)

    def get_batch_size(self):
        return self.batch_size

    def get_batch(self, names):
        if self.index >= len(self.image_paths):
            return None

        batch_paths = self.image_paths[self.index : self.index + self.batch_size]
        if len(batch_paths) < self.batch_size:
            return None

        for i, image_path in enumerate(batch_paths):
            self.host_batch[i] = preprocess_image(image_path, self.input_hw)

        self.index += self.batch_size
        cuda.memcpy_htod(self.device_input, self.host_batch)
        print(
            f"Calibrating batch {self.index // self.batch_size}/"
            f"{len(self.image_paths) // self.batch_size}",
            flush=True,
        )
        return [int(self.device_input)]

    def read_calibration_cache(self):
        if self.cache_file.exists():
            print(f"Using calibration cache: {self.cache_file}")
            return self.cache_file.read_bytes()
        return None

    def write_calibration_cache(self, cache):
        self.cache_file.parent.mkdir(parents=True, exist_ok=True)
        self.cache_file.write_bytes(cache)
        print(f"Wrote calibration cache: {self.cache_file}")


def get_input_shape(network, requested_shape):
    input_tensor = network.get_input(0)
    shape = tuple(input_tensor.shape)
    if any(dim < 0 for dim in shape):
        if requested_shape is None:
            raise ValueError(
                f"ONNX input {input_tensor.name!r} is dynamic ({shape}); "
                "pass --input-shape N,C,H,W."
            )
        return tuple(requested_shape)
    return shape


def set_memory_pool(config, workspace_mib):
    bytes_size = int(workspace_mib) << 20
    if hasattr(config, "set_memory_pool_limit"):
        config.set_memory_pool_limit(trt.MemoryPoolType.WORKSPACE, bytes_size)
    else:
        config.max_workspace_size = bytes_size


def keep_only_outputs(network, output_names):
    if not output_names:
        return

    wanted = set(output_names)
    existing = {network.get_output(i).name for i in range(network.num_outputs)}
    missing = sorted(wanted - existing)
    if missing:
        raise ValueError(
            f"Requested output(s) not found: {missing}. Existing outputs: {sorted(existing)}"
        )

    for index in reversed(range(network.num_outputs)):
        tensor = network.get_output(index)
        if tensor.name not in wanted:
            network.unmark_output(tensor)


def constrain_layers_to_fp16(network, patterns):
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


def _plugin_field(name, value, dtype):
    field_type = trt.PluginFieldType.INT32 if dtype == np.int32 else trt.PluginFieldType.FLOAT32
    return trt.PluginField(name, np.array([value], dtype=dtype), field_type)


def _slice_tensor(network, tensor, start, shape):
    return network.add_slice(tensor, start, shape, (1, 1, 1)).get_output(0)


def _elementwise(network, lhs, rhs, op):
    return network.add_elementwise(lhs, rhs, op).get_output(0)


def _xywh_to_xyxy(network, boxes_xywh):
    x = _slice_tensor(network, boxes_xywh, (0, 0, 0), (boxes_xywh.shape[0], boxes_xywh.shape[1], 1))
    y = _slice_tensor(network, boxes_xywh, (0, 0, 1), (boxes_xywh.shape[0], boxes_xywh.shape[1], 1))
    w = _slice_tensor(network, boxes_xywh, (0, 0, 2), (boxes_xywh.shape[0], boxes_xywh.shape[1], 1))
    h = _slice_tensor(network, boxes_xywh, (0, 0, 3), (boxes_xywh.shape[0], boxes_xywh.shape[1], 1))

    half = network.add_constant((1, 1, 1), np.array([0.5], dtype=np.float32)).get_output(0)
    half_w = _elementwise(network, w, half, trt.ElementWiseOperation.PROD)
    half_h = _elementwise(network, h, half, trt.ElementWiseOperation.PROD)

    x1 = _elementwise(network, x, half_w, trt.ElementWiseOperation.SUB)
    y1 = _elementwise(network, y, half_h, trt.ElementWiseOperation.SUB)
    x2 = _elementwise(network, x, half_w, trt.ElementWiseOperation.SUM)
    y2 = _elementwise(network, y, half_h, trt.ElementWiseOperation.SUM)

    concat = network.add_concatenation([x1, y1, x2, y2])
    concat.axis = 2
    return concat.get_output(0)


def _find_plugin_creator(plugin_name):
    trt.init_libnvinfer_plugins(None, "")
    registry = trt.get_plugin_registry()
    creator = registry.get_plugin_creator(plugin_name, "1", "")
    if creator is not None:
        return creator
    available = sorted(c.name for c in registry.plugin_creator_list)
    raise RuntimeError(
        "%s plugin is not registered. Available plugins include: %s"
        % (plugin_name, ", ".join(name for name in available if "NMS" in name))
    )


def add_efficient_nms(network, raw_output_name, score_threshold, iou_threshold, max_output_boxes):
    if network.num_outputs != 1:
        raise ValueError(
            "--efficient-nms expects exactly one raw YOLO output after --outputs filtering, "
            "got: %s" % [network.get_output(i).name for i in range(network.num_outputs)]
        )

    raw = network.get_output(0)
    if raw_output_name and raw.name != raw_output_name:
        raise ValueError("EfficientNMS raw output mismatch: expected %s, got %s" % (raw_output_name, raw.name))

    raw_shape = tuple(raw.shape)
    if len(raw_shape) != 3:
        raise ValueError("EfficientNMS expects YOLO output [B,N,5+C], got %s" % (raw_shape,))
    if any(dim < 0 for dim in raw_shape):
        raise ValueError(
            "EfficientNMS helper currently requires static YOLO output B, N and C, got %s. "
            "Build/export ONNX with static input/output shapes." % (raw_shape,)
        )
    if raw_shape[2] <= 5:
        raise ValueError("YOLO output last dim must be 5 + num_classes, got %s" % (raw_shape,))

    batch_dim, num_boxes, attrs = raw_shape
    num_classes = attrs - 5
    boxes_xywh = _slice_tensor(network, raw, (0, 0, 0), (batch_dim, num_boxes, 4))
    boxes = _xywh_to_xyxy(network, boxes_xywh)
    objectness = _slice_tensor(network, raw, (0, 0, 4), (batch_dim, num_boxes, 1))
    class_scores = _slice_tensor(network, raw, (0, 0, 5), (batch_dim, num_boxes, num_classes))
    scores = network.add_elementwise(objectness, class_scores, trt.ElementWiseOperation.PROD).get_output(0)

    creator = _find_plugin_creator("EfficientNMS_TRT")
    fields = trt.PluginFieldCollection([
        _plugin_field("score_threshold", float(score_threshold), np.float32),
        _plugin_field("iou_threshold", float(iou_threshold), np.float32),
        _plugin_field("max_output_boxes", int(max_output_boxes), np.int32),
        _plugin_field("background_class", -1, np.int32),
        _plugin_field("score_activation", 0, np.int32),
        _plugin_field("box_coding", 0, np.int32),
    ])
    plugin = creator.create_plugin("EfficientNMS_TRT", fields)
    if plugin is None:
        raise RuntimeError("Failed to create EfficientNMS_TRT plugin")
    nms_layer = network.add_plugin_v2([boxes, scores], plugin)
    if nms_layer is None:
        raise RuntimeError("Failed to add EfficientNMS_TRT layer")

    for index in reversed(range(network.num_outputs)):
        network.unmark_output(network.get_output(index))

    output_names = ("num_detections", "detection_boxes", "detection_scores", "detection_classes")
    for index, name in enumerate(output_names):
        tensor = nms_layer.get_output(index)
        tensor.name = name
        network.mark_output(tensor)
    return output_names


def parse_args():
    parser = argparse.ArgumentParser()
    parser.add_argument(
        "--onnx",
        default="/home/ubuntu/catkin_ws/src/yolov5_tph_ros/src/yolov5/best.onnx",
        help="Path to ONNX model.",
    )
    parser.add_argument(
        "--calib-dir",
        default="/home/ubuntu/yolov5/Anti-UAV-SUM-datsets_sampled_1500",
        help="Directory with calibration images or a YOLO dataset root.",
    )
    parser.add_argument(
        "--engine",
        default="/home/ubuntu/catkin_ws/src/yolov5_tph_ros/src/yolov5/best_int8.engine",
        help="Output TensorRT engine path.",
    )
    parser.add_argument(
        "--cache",
        default="/home/ubuntu/catkin_ws/src/yolov5_tph_ros/src/yolov5/best_int8_calib.cache",
        help="INT8 calibration cache path.",
    )
    parser.add_argument("--batch-size", type=int, default=1)
    parser.add_argument("--calib-count", type=int, default=512)
    parser.add_argument("--workspace", type=int, default=4096, help="MiB")
    parser.add_argument(
        "--outputs",
        default="output",
        help=(
            "Comma-separated TensorRT outputs to keep. Use an empty string to keep "
            "all ONNX outputs."
        ),
    )
    parser.add_argument(
        "--efficient-nms",
        action="store_true",
        help="Append TensorRT EfficientNMS_TRT plugin and output final boxes/scores/classes.",
    )
    parser.add_argument(
        "--efficient-nms-score-threshold",
        "--efficient-nms-score-thres",
        dest="efficient_nms_score_threshold",
        type=float,
        default=0.001,
        help="Score threshold baked into EfficientNMS. Runtime confidence_threshold still filters results after inference.",
    )
    parser.add_argument(
        "--efficient-nms-iou-threshold",
        "--efficient-nms-iou-thres",
        dest="efficient_nms_iou_threshold",
        type=float,
        default=0.45,
        help="IoU threshold baked into EfficientNMS.",
    )
    parser.add_argument(
        "--efficient-nms-max-output-boxes",
        "--efficient-nms-max-output",
        dest="efficient_nms_max_output_boxes",
        type=int,
        default=1000,
        help="Maximum detections per image emitted by EfficientNMS.",
    )
    parser.add_argument(
        "--no-fp16",
        action="store_true",
        help="Disable FP16 fallback when building the INT8 engine.",
    )
    parser.add_argument(
        "--fp16-layer-patterns",
        default="/attn/,/det/att/,MatMul,norm,Softmax",
        help=(
            "Comma-separated substrings. Matching layers are constrained to FP16 "
            "to work around TensorRT INT8 builder issues in attention branches. "
            "Use an empty string to disable."
        ),
    )
    parser.add_argument(
        "--precision-constraints",
        choices=("prefer", "obey"),
        default="prefer",
        help="How TensorRT should handle per-layer precision constraints.",
    )
    parser.add_argument(
        "--input-shape",
        type=lambda value: tuple(int(x) for x in value.split(",")),
        default=None,
        help="Required only for dynamic ONNX input, for example 1,3,640,640.",
    )
    parser.add_argument("--seed", type=int, default=0)
    return parser.parse_args()


def main():
    args = parse_args()
    onnx_path = Path(args.onnx)
    engine_path = Path(args.engine)
    cache_path = Path(args.cache)

    if not onnx_path.exists():
        raise FileNotFoundError(f"ONNX file does not exist: {onnx_path}")

    logger = trt.Logger(trt.Logger.INFO)
    explicit_batch = 1 << int(trt.NetworkDefinitionCreationFlag.EXPLICIT_BATCH)
    builder = trt.Builder(logger)
    network = builder.create_network(explicit_batch)
    parser = trt.OnnxParser(network, logger)

    print(f"Parsing ONNX: {onnx_path}")
    if not parser.parse(onnx_path.read_bytes()):
        for i in range(parser.num_errors):
            print(parser.get_error(i))
        raise RuntimeError("Failed to parse ONNX")

    output_names = [name.strip() for name in args.outputs.split(",") if name.strip()]
    keep_only_outputs(network, output_names)
    if args.efficient_nms:
        raw_output_name = output_names[0] if output_names else ""
        nms_outputs = add_efficient_nms(
            network,
            raw_output_name,
            args.efficient_nms_score_threshold,
            args.efficient_nms_iou_threshold,
            args.efficient_nms_max_output_boxes,
        )
        print(
            "Added EfficientNMS_TRT outputs: %s "
            "(score_threshold=%.4f iou_threshold=%.4f max_output_boxes=%d)"
            % (
                list(nms_outputs),
                args.efficient_nms_score_threshold,
                args.efficient_nms_iou_threshold,
                args.efficient_nms_max_output_boxes,
            )
        )
    print(f"Network outputs: {[network.get_output(i).name for i in range(network.num_outputs)]}")

    fp16_patterns = [
        pattern.strip() for pattern in args.fp16_layer_patterns.split(",") if pattern.strip()
    ]
    fp16_layer_count = constrain_layers_to_fp16(network, fp16_patterns)
    if fp16_layer_count:
        print(
            f"Constrained {fp16_layer_count} layer(s) to FP16 using patterns: "
            f"{fp16_patterns}"
        )

    if not builder.platform_has_fast_int8:
        raise RuntimeError("This platform does not report fast INT8 support")

    input_tensor = network.get_input(0)
    input_shape = get_input_shape(network, args.input_shape)
    print(f"Network input: {input_tensor.name} {input_shape}")

    images = find_images(args.calib_dir)
    if not images:
        raise RuntimeError(f"No calibration images found under {args.calib_dir}")
    random.Random(args.seed).shuffle(images)

    usable_count = min(args.calib_count, len(images))
    usable_count -= usable_count % args.batch_size
    if usable_count <= 0:
        raise RuntimeError(
            f"Need at least {args.batch_size} images, found {len(images)}"
        )
    images = images[:usable_count]
    print(f"Using {len(images)} calibration images from {args.calib_dir}")

    config = builder.create_builder_config()
    set_memory_pool(config, args.workspace)
    config.set_flag(trt.BuilderFlag.INT8)
    if not args.no_fp16 and builder.platform_has_fast_fp16:
        config.set_flag(trt.BuilderFlag.FP16)
    if fp16_layer_count:
        if args.precision_constraints == "obey":
            config.set_flag(trt.BuilderFlag.OBEY_PRECISION_CONSTRAINTS)
        else:
            config.set_flag(trt.BuilderFlag.PREFER_PRECISION_CONSTRAINTS)
    config.int8_calibrator = ImageEntropyCalibrator(
        images, input_shape, cache_path, args.batch_size
    )

    if any(dim < 0 for dim in input_tensor.shape):
        profile = builder.create_optimization_profile()
        profile.set_shape(input_tensor.name, input_shape, input_shape, input_shape)
        config.add_optimization_profile(profile)

    print("Building INT8 engine. This can take several minutes...")
    engine_bytes = builder.build_serialized_network(network, config)
    if engine_bytes is None:
        raise RuntimeError("TensorRT failed to build the INT8 engine")

    engine_path.parent.mkdir(parents=True, exist_ok=True)
    engine_path.write_bytes(engine_bytes)
    print(f"Saved engine: {engine_path}")


if __name__ == "__main__":
    main()
