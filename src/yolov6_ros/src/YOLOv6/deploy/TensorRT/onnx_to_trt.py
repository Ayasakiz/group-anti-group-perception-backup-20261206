# onnx_to_tensorrt.py
#
# Copyright 1993-2019 NVIDIA Corporation.  All rights reserved.
#
# NOTICE TO LICENSEE:
#
# This source code and/or documentation ("Licensed Deliverables") are
# subject to NVIDIA intellectual property rights under U.S. and
# international Copyright laws.
#
# These Licensed Deliverables contained herein is PROPRIETARY and
# CONFIDENTIAL to NVIDIA and is being provided under the terms and
# conditions of a form of NVIDIA software license agreement by and
# between NVIDIA and Licensee ("License Agreement") or electronically
# accepted by Licensee.  Notwithstanding any terms or conditions to
# the contrary in the License Agreement, reproduction or disclosure
# of the Licensed Deliverables to any third party without the express
# written consent of NVIDIA is prohibited.
#
# NOTWITHSTANDING ANY TERMS OR CONDITIONS TO THE CONTRARY IN THE
# LICENSE AGREEMENT, NVIDIA MAKES NO REPRESENTATION ABOUT THE
# SUITABILITY OF THESE LICENSED DELIVERABLES FOR ANY PURPOSE.  IT IS
# PROVIDED "AS IS" WITHOUT EXPRESS OR IMPLIED WARRANTY OF ANY KIND.
# NVIDIA DISCLAIMS ALL WARRANTIES WITH REGARD TO THESE LICENSED
# DELIVERABLES, INCLUDING ALL IMPLIED WARRANTIES OF MERCHANTABILITY,
# NONINFRINGEMENT, AND FITNESS FOR A PARTICULAR PURPOSE.
# NOTWITHSTANDING ANY TERMS OR CONDITIONS TO THE CONTRARY IN THE
# LICENSE AGREEMENT, IN NO EVENT SHALL NVIDIA BE LIABLE FOR ANY
# SPECIAL, INDIRECT, INCIDENTAL, OR CONSEQUENTIAL DAMAGES, OR ANY
# DAMAGES WHATSOEVER RESULTING FROM LOSS OF USE, DATA OR PROFITS,
# WHETHER IN AN ACTION OF CONTRACT, NEGLIGENCE OR OTHER TORTIOUS
# ACTION, ARISING OUT OF OR IN CONNECTION WITH THE USE OR PERFORMANCE
# OF THESE LICENSED DELIVERABLES.
#
# U.S. Government End Users.  These Licensed Deliverables are a
# "commercial item" as that term is defined at 48 C.F.R. 2.101 (OCT
# 1995), consisting of "commercial computer software" and "commercial
# computer software documentation" as such terms are used in 48
# C.F.R. 12.212 (SEPT 1995) and is provided to the U.S. Government
# only as a commercial end item.  Consistent with 48 C.F.R.12.212 and
# 48 C.F.R. 227.7202-1 through 227.7202-4 (JUNE 1995), all
# U.S. Government End Users acquire the Licensed Deliverables with
# only those rights set forth herein.
#
# Any use of the Licensed Deliverables in individual and commercial
# software must include, in the user documentation and internal
# comments to the code, the above Disclaimer and U.S. Government End
# Users Notice.
#
from __future__ import print_function

import argparse
import traceback
import sys
from pathlib import Path
import tensorrt as trt

MAX_BATCH_SIZE = 1


def parse_csv(value):
    if not value:
        return []
    return [item.strip() for item in value.split(",") if item.strip()]


def set_workspace(config, workspace_mib):
    workspace_bytes = int(workspace_mib) << 20
    if hasattr(config, "set_memory_pool_limit"):
        config.set_memory_pool_limit(trt.MemoryPoolType.WORKSPACE, workspace_bytes)
    else:
        config.max_workspace_size = workspace_bytes


def build_serialized_engine(builder, network, config):
    if hasattr(builder, "build_serialized_network"):
        serialized_engine = builder.build_serialized_network(network, config)
        if serialized_engine is None:
            return None
        return bytes(serialized_engine)

    engine = builder.build_engine(network, config)
    if engine is None:
        return None
    return engine.serialize()


def constrain_layers_to_fp16(network, name_patterns=None, layer_types=None):
    name_patterns = name_patterns or []
    layer_types = set(layer_types or [])
    constrained = []

    for index in range(network.num_layers):
        layer = network.get_layer(index)
        layer_name = layer.name or ""
        layer_type = str(layer.type).split(".")[-1]
        name_matched = any(pattern in layer_name for pattern in name_patterns)
        type_matched = layer_type in layer_types
        if not name_matched and not type_matched:
            continue

        layer.precision = trt.float16
        for output_index in range(layer.num_outputs):
            output = layer.get_output(output_index)
            if output is not None and output.dtype in (trt.float32, trt.float16):
                layer.set_output_type(output_index, trt.float16)
        constrained.append(layer_name)

    return constrained


def build_engine_from_onnx(model_name,
                           dtype,
                           verbose=False,
                           int8_calib=False,
                           calib_loader=None,
                           calib_cache=None,
                           workspace=1024,
                           enable_fp16=True,
                           use_heuristic=False,
                           tactic_sources=None,
                           fp32_layer_names=None,
                           fp16_layer_names=None,
                           fp16_layer_types=None,
                           precision_constraints="prefer",
                           ):
    """Initialization routine."""
    if dtype == "int8":
        t_dtype = trt.DataType.INT8
    elif dtype == "fp16":
        t_dtype = trt.DataType.HALF
    elif dtype == "fp32":
        t_dtype = trt.DataType.FLOAT
    else:
        raise ValueError("Unsupported data type: %s" % dtype)

    if trt.__version__[0] < '8':
        print('Exit, trt.version should be >=8. Now your trt version is ', trt.__version__[0])

    network_flags = 1 << int(trt.NetworkDefinitionCreationFlag.EXPLICIT_BATCH)
    if dtype == "int8" and calib_loader is None:
        print('QAT enabled!')
        network_flags = network_flags | (1 << int(trt.NetworkDefinitionCreationFlag.EXPLICIT_PRECISION))

    """Build a TensorRT engine from ONNX"""
    TRT_LOGGER = trt.Logger(trt.Logger.VERBOSE) if verbose else trt.Logger()
    with trt.Builder(TRT_LOGGER) as builder, builder.create_network(flags=network_flags) as network, \
            trt.OnnxParser(network, TRT_LOGGER) as parser:
        with open(model_name, 'rb') as model:
            if not parser.parse(model.read()):
                print('ERROR: ONNX Parse Failed')
                for error in range(parser.num_errors):
                    print(parser.get_error(error))
                    return None

        input_tensor = network.get_input(0)
        input_shape = tuple(input_tensor.shape)
        print('Network input: {} {}'.format(input_tensor.name, input_shape))
        if int8_calib and calib_loader is not None and len(input_shape) == 4 and input_shape[0] > 0:
            if input_shape[0] != calib_loader.batch_size:
                raise ValueError(
                    'Calibration batch-size ({}) must match fixed ONNX batch dimension ({}). '
                    'Use --batch-size {} or re-export ONNX with a different batch.'.format(
                        calib_loader.batch_size, input_shape[0], input_shape[0])
                )

        print('Building an engine.  This would take a while...')
        print('(Use "--verbose" or "-v" to enable verbose logging.)')
        config = builder.create_builder_config()
        set_workspace(config, workspace)
        if t_dtype == trt.DataType.HALF:
            config.set_flag(trt.BuilderFlag.FP16)

        if t_dtype == trt.DataType.INT8:
            print('trt.DataType.INT8')
            config.set_flag(trt.BuilderFlag.INT8)
            if enable_fp16 and builder.platform_has_fast_fp16:
                config.set_flag(trt.BuilderFlag.FP16)

            if int8_calib:
                from calibrator import Calibrator
                config.int8_calibrator = Calibrator(calib_loader, calib_cache)
                print('Int8 calibation is enabled.')

        constrained_fp16_layers = []
        if t_dtype == trt.DataType.INT8 and enable_fp16:
            constrained_fp16_layers = constrain_layers_to_fp16(
                network, fp16_layer_names, fp16_layer_types)
            if constrained_fp16_layers:
                if precision_constraints == "obey":
                    config.set_flag(trt.BuilderFlag.OBEY_PRECISION_CONSTRAINTS)
                else:
                    config.set_flag(trt.BuilderFlag.PREFER_PRECISION_CONSTRAINTS)
                print('Constrained {} layer(s) to FP16.'.format(len(constrained_fp16_layers)))
                if verbose:
                    for layer_name in constrained_fp16_layers:
                        print('  FP16 layer: {}'.format(layer_name))

        if use_heuristic and hasattr(trt.BuilderFlag, "ENABLE_TACTIC_HEURISTIC"):
            config.set_flag(trt.BuilderFlag.ENABLE_TACTIC_HEURISTIC)

        if tactic_sources:
            sources = config.get_tactic_sources()
            for source_name, enabled in tactic_sources.items():
                if not hasattr(trt.TacticSource, source_name):
                    raise ValueError("Unsupported tactic source: {}".format(source_name))
                source = 1 << int(getattr(trt.TacticSource, source_name))
                if enabled:
                    sources |= source
                else:
                    sources &= ~source
            config.set_tactic_sources(sources)

        engine = build_serialized_engine(builder, network, config)

        try:
            assert engine
        except AssertionError:
            _, _, tb = sys.exc_info()
            traceback.print_tb(tb)  # Fixed format
            tb_info = traceback.extract_tb(tb)
            _, line, _, text = tb_info[-1]
            raise AssertionError(
                "Parsing failed on line {} in statement {}".format(line, text)
            )

        return engine


def main():
    """Create a TensorRT engine for ONNX-based YOLO."""
    parser = argparse.ArgumentParser()
    parser.add_argument(
        '-v', '--verbose', action='store_true',
        help='enable verbose output (for debugging)')
    parser.add_argument(
        '-m', '--model', type=str, required=True,
        help=('onnx model path'))
    parser.add_argument(
        '-d', '--dtype', type=str, required=True,
        help='one type of int8, fp16, fp32')
    parser.add_argument(
        '--qat', action='store_true',
        help='whether the onnx model is qat; if it is, the int8 calibrator is not needed')
    # If enable int8(not post-QAT model), then set the following
    parser.add_argument('--img-size', nargs='+', type=int,
                        default=[640, 640], help='image size of model input, the order is: height width')
    parser.add_argument('--batch-size', type=int,
                        default=1, help='batch size for INT8 calibration')
    parser.add_argument('--num-calib-batch', default=6, type=int,
                        help='Number of batches for calibration')
    parser.add_argument('--calib-img-dir', default='../coco/images/train2017', type=str,
                        help='Number of batches for calibration')
    parser.add_argument('--calib-cache', default='./yolov6s_calibration.cache', type=str,
                        help='Path of calibration cache')
    parser.add_argument('--workspace', default=1024, type=int,
                        help='TensorRT workspace size in MiB')
    parser.add_argument('--no-fp16', action='store_true',
                        help='Disable FP16 fallback while building INT8')
    parser.add_argument('--heuristic', action='store_true',
                        help='Enable TensorRT tactic heuristic to reduce build-time memory pressure')
    parser.add_argument('--disable-edge-mask-tactics', action='store_true',
                        help='Disable EDGE_MASK_CONVOLUTIONS tactics, which can use large temporary memory')
    parser.add_argument('--fp16-layer-patterns', default='/detect/,ConvTranspose',
                        help='Comma-separated layer-name substrings to force FP16 during INT8 build; empty disables')
    parser.add_argument('--fp16-layer-types', default='DECONVOLUTION',
                        help='Comma-separated TensorRT layer types to force FP16 during INT8 build; empty disables')
    parser.add_argument('--precision-constraints', choices=['prefer', 'obey'], default='prefer',
                        help='How TensorRT should apply per-layer FP16 constraints')

    args = parser.parse_args()


    if args.dtype == "int8" and not args.qat:
        from calibrator import DataLoader, Calibrator
        if len(args.img_size) == 1:
            args.img_size = [args.img_size[0], args.img_size[0]]
        required_images = args.batch_size * args.num_calib_batch
        print('INT8 calibration will use {} images: batch-size={} num-calib-batch={}'.format(
            required_images, args.batch_size, args.num_calib_batch))
        calib_loader = DataLoader(args.batch_size, args.num_calib_batch, args.calib_img_dir,
                                  args.img_size[1], args.img_size[0])
        tactic_sources = None
        if args.disable_edge_mask_tactics:
            tactic_sources = {"EDGE_MASK_CONVOLUTIONS": False}
        engine = build_engine_from_onnx(args.model, args.dtype, args.verbose,
                              int8_calib=True, calib_loader=calib_loader, calib_cache=args.calib_cache,
                              workspace=args.workspace, enable_fp16=not args.no_fp16,
                              use_heuristic=args.heuristic, tactic_sources=tactic_sources,
                              fp16_layer_names=parse_csv(args.fp16_layer_patterns),
                              fp16_layer_types=parse_csv(args.fp16_layer_types),
                              precision_constraints=args.precision_constraints)
    else:
        engine = build_engine_from_onnx(args.model, args.dtype, args.verbose,
                              workspace=args.workspace, enable_fp16=not args.no_fp16,
                              use_heuristic=args.heuristic)

    if engine is None:
        raise SystemExit('ERROR: failed to build the TensorRT engine!')

    engine_path = args.model.replace('.onnx', '.trt')
    if args.dtype == "int8" and not args.qat:
        engine_path = args.model.replace('.onnx', '-int8-{}-{}-minmax.trt'.format(args.batch_size, args.num_calib_batch))

    Path(engine_path).parent.mkdir(parents=True, exist_ok=True)
    with open(engine_path, 'wb') as f:
        f.write(engine)
    print('Serialized the TensorRT engine to file: %s' % engine_path)


if __name__ == '__main__':
    main()
