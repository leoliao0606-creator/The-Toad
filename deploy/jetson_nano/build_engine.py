"""Build on the target Nano with JetPack TensorRT 8.2 (Python 3.6)."""
import argparse
import hashlib
import json
from pathlib import Path
import platform


def main():
    import tensorrt as trt
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--onnx', default='yolo26n.onnx')
    parser.add_argument('--engine', default='yolo26n.engine')
    parser.add_argument('--workspace-mib', type=int, default=128)
    parser.add_argument('--imgsz', type=int, default=320)
    parser.add_argument('--height', type=int, help='Static rectangular input height')
    parser.add_argument('--width', type=int, help='Static rectangular input width')
    args = parser.parse_args()
    if args.workspace_mib <= 0 or args.imgsz < 32 or args.imgsz % 32:
        parser.error('Workspace must be positive; image size must be a positive multiple of 32')
    height,width=args.height or args.imgsz,args.width or args.imgsz
    if min(height,width)<32 or height%32 or width%32:
        parser.error('Input height and width must be positive multiples of 32')
    logger = trt.Logger(trt.Logger.INFO)
    trt.init_libnvinfer_plugins(logger, '')
    builder = trt.Builder(logger)
    network = builder.create_network(1 << int(trt.NetworkDefinitionCreationFlag.EXPLICIT_BATCH))
    onnx_parser = trt.OnnxParser(network, logger)
    model = Path(args.onnx).read_bytes()
    if not onnx_parser.parse(model):
        raise RuntimeError('\n'.join(str(onnx_parser.get_error(i)) for i in range(onnx_parser.num_errors)))
    if network.num_inputs != 1 or tuple(network.get_input(0).shape) != (1, 3, height, width):
        raise ValueError('Unexpected static input size')
    anchors = sum((height // stride)*(width // stride) for stride in (8,16,32))
    if network.num_outputs != 1 or tuple(network.get_output(0).shape) != (1, 84, anchors):
        raise ValueError('Expected the raw COCO head with 84 channels')
    config = builder.create_builder_config()
    config.max_workspace_size = args.workspace_mib * 1024 * 1024
    config.set_flag(trt.BuilderFlag.FP16)
    engine = builder.build_engine(network, config)
    if engine is None:
        raise RuntimeError('Engine build failed; retain the full TensorRT log')
    payload = bytes(engine.serialize())
    Path(args.engine).write_bytes(payload)
    metadata = {'tensorrt': trt.__version__, 'architecture': platform.machine(),
                'onnx_sha256': hashlib.sha256(model).hexdigest(),
                'engine_sha256': hashlib.sha256(payload).hexdigest(),
                'workspace_mib': args.workspace_mib, 'imgsz': args.imgsz, 'fp16_enabled': True,
                'input_shape':[1,3,height,width],
                'note': 'Workspace is not a cap on total host/device memory.'}
    Path(args.engine + '.json').write_text(json.dumps(metadata, indent=2))
    print(json.dumps(metadata, indent=2))


if __name__ == '__main__':
    main()
