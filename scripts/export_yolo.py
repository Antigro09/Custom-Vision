#!/usr/bin/env python3
"""Export a trusted local YOLO26 checkpoint to static ONNX and optional FP16 TensorRT."""
import argparse
import hashlib
import json
import os
from pathlib import Path
import shutil
import subprocess
import sys

ROOT = Path(__file__).resolve().parents[1]
CACHE = ROOT / '.cache' / 'ultralytics'
CACHE.mkdir(parents=True, exist_ok=True)
os.environ.setdefault('YOLO_CONFIG_DIR', str(CACHE))
os.environ['YOLO_AUTOINSTALL'] = 'false'


def validate_export_shapes(inputs, outputs, task, input_size):
    """Check the static runtime contract before building an engine or manifest.

    This helper only consumes Python shapes; validating an exported contract does
    not require importing ONNX, Torch, Ultralytics, or a CUDA runtime.
    """
    if task not in ('detect', 'segment'):
        raise ValueError('Only detect and segment exports are supported')
    expected_input = [1, 3, input_size[1], input_size[0]]
    if len(inputs) != 1 or list(next(iter(inputs.values()))) != expected_input:
        raise ValueError(f'Expected one static RGB input {expected_input}; got {inputs}')
    expected_count = 2 if task == 'segment' else 1
    if len(outputs) != expected_count:
        raise ValueError(f'Expected {expected_count} {task} output tensor(s); got {outputs}')
    if any(not shape or any(type(dimension) is not int or dimension <= 0 for dimension in shape)
           for shape in outputs.values()):
        raise ValueError(f'Output dimensions must be positive static integers; got {outputs}')
    boxes = [shape for shape in outputs.values() if len(shape) == 3 and shape[0] == 1]
    prototypes = [shape for shape in outputs.values() if len(shape) == 4 and shape[0] == 1]
    if len(boxes) != 1 or len(prototypes) != (1 if task == 'segment' else 0):
        raise ValueError(f'Expected one rank-3 prediction and rank-4 prototypes only for segment; got {outputs}')
    mask_channels = prototypes[0][1] if prototypes else 0
    if prototypes:
        shape = prototypes[0]
        if not 1 <= mask_channels <= 128 or mask_channels * shape[2] * shape[3] > 128 * 320 * 320:
            raise ValueError(f'Mask prototype dimensions exceed runtime limits; got {shape}')
    if not 1 <= boxes[0][1] <= 300 or boxes[0][2] != 6 + mask_channels:
        raise ValueError(f'Expected YOLO26 end-to-end [1,N,{6 + mask_channels}], N in1..300; got {outputs}')


def validate_raw_head(outputs, labels, width, height, operators):
    """An additional class adds one score per anchor, never a fixed detection budget."""
    anchors = sum((width // stride) * (height // stride) for stride in (8, 16, 32))
    if labels not in (["fuel"], ["robot"], ["fuel", "robot"]):
        raise ValueError("Unsupported raw detector class order")
    if list(outputs.values()) != [[1, 4 + len(labels), anchors]] or "TopK" in operators:
        raise ValueError("Expected every raw anchor with no TopK operator")


def limit_fuel_candidates(graph, limit):
    """Keep the best raw fuel proposals on GPU, then apply bounded classwise NMS on host.

    The one-to-many head used by validation is different from the NMS-free head.
    For one class its raw channel 4 is the score. Gather returns [1,5,K] xywh+score.
    """
    import onnx
    from onnx import helper, TensorProto as T
    if type(limit) is not int or not 1 <= limit <= 300:
        raise ValueError("Candidate limit must be in 1..300")
    if len(graph.graph.output) != 1:
        raise ValueError("Top-K fuel requires one detector output")
    output = graph.graph.output[0]
    shape = [d.dim_value for d in output.type.tensor_type.shape.dim]
    if len(shape)!=3 or shape[:2]!=[1,5] or shape[2]<limit or output.type.tensor_type.elem_type!=T.FLOAT:
        raise ValueError(f"Expected single-class FP32 raw [1,5,N], got {shape}")
    raw = output.name
    for key, value in [('fuel_channel',4), ('fuel_limit',limit), ('fuel_flat',-1)]:
        graph.graph.initializer.append(helper.make_tensor(key,T.INT64,[1],[value]))
    graph.graph.node.extend([
        helper.make_node('Gather',[raw,'fuel_channel'],['fuel_logits'],axis=1),
        helper.make_node('TopK',['fuel_logits','fuel_limit'],['fuel_scores','fuel_indices'],axis=2,largest=1,sorted=1),
        helper.make_node('Reshape',['fuel_indices','fuel_flat'],['fuel_order']),
        helper.make_node('Gather',[raw,'fuel_order'],['fuel_candidates'],axis=2)])
    output.CopyFrom(helper.make_tensor_value_info('fuel_candidates',T.FLOAT,[1,5,limit]))
    onnx.checker.check_model(graph)


def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('--weights',type=Path,required=True,help='Trusted local .pt checkpoint; no implicit model download')
    p.add_argument('--output-dir',type=Path,required=True)
    p.add_argument('--width',type=int,default=640)
    p.add_argument('--height',type=int,default=640)
    p.add_argument('--max-detections',type=int,default=64,
                   help='Legacy TopK or end-to-end exports only. Ignored for the full FUEL head.')
    head = p.add_mutually_exclusive_group()
    head.add_argument('--raw-full',action='store_true',help='Return every one-to-many FUEL or robot candidate, without TopK')
    head.add_argument('--raw-topk',action='store_true',help='Reproduce a legacy fixed TopK export for comparison')
    head.add_argument('--end-to-end',action='store_true',help='Use the model-specific end-to-end head')
    p.add_argument('--build-engine',action='store_true')
    args=p.parse_args()
    if not args.weights.is_file(): p.error('weights must be an existing trusted checkpoint')
    if any(v < 32 or v > 1280 or v % 32 for v in (args.width,args.height)): p.error('dimensions must be multiples of32 in32..1280')
    if not 1<=args.max_detections<=300: p.error('max-detections must be in1..300')
    import ultralytics
    from ultralytics import YOLO
    import torch
    if ultralytics.__version__!='8.4.150': p.error('Use scripts/setup_yolo_tools.sh and .venv-export/bin/python (pinned8.4.150)')
    torch.set_num_threads(2)
    output=args.output_dir.resolve()
    output.mkdir(parents=True,exist_ok=True)
    checkpoint=output/args.weights.name
    if checkpoint != args.weights.resolve(): shutil.copy2(args.weights,checkpoint)
    model=YOLO(str(checkpoint))
    if model.task not in ('detect','segment'): p.error('Only object detection and instance segmentation are supported')
    model_name=type(model.model.model[-1]).__name__
    labels=[model.names[index] for index in range(len(model.names))]
    detect = model.task == 'detect'
    if args.raw_topk and not (detect and labels == ['fuel']):
        p.error('Legacy TopK only supports a single FUEL class')
    if args.raw_full and not (detect and labels in (['fuel'], ['robot'], ['fuel','robot'])):
        p.error('Raw export requires fuel, robot, or ordered fuel + robot')
    raw = args.raw_full or (detect and labels in (['fuel'], ['fuel','robot']) and not args.end_to_end)
    # In the pinned exporter nms=None selects raw xywh, nms=False selects one-to-one.
    # FP32 I/O, fixed batch1. TensorRT selects
    # FP16 internal kernels later. No package auto-installs or system changes.
    exported=Path(model.export(format='onnx',imgsz=[args.height,args.width],batch=1,
                              dynamic=False,simplify=False,opset=17,nms=None if raw else False,
                              quantize=None,device='cpu',
                              **({} if raw and not args.raw_topk else {"max_det": args.max_detections})))
    import onnx
    graph=onnx.load(str(exported));onnx.checker.check_model(graph)
    if args.raw_topk:
        limit_fuel_candidates(graph,args.max_detections)
    # Ultralytics embeds the absolute training path in the default description.
    for prop in graph.metadata_props:
        if prop.key == 'description':
            prop.value = 'Ultralytics YOLO26, team 1086 local evaluation'
    onnx.save(graph,str(exported))
    inputs={node.name:[dim.dim_value for dim in node.type.tensor_type.shape.dim] for node in graph.graph.input}
    outputs={node.name:[dim.dim_value for dim in node.type.tensor_type.shape.dim] for node in graph.graph.output}
    if raw:
        if list(inputs.values())!=[[1,3,args.height,args.width]]:
            raise ValueError('Unexpected input dimensions')
        if not args.raw_topk:
            validate_raw_head(outputs,labels,args.width,args.height,(node.op_type for node in graph.graph.node))
    else:
        validate_export_shapes(inputs,outputs,model.task,[args.width,args.height])
    metadata={'ultralytics_version':ultralytics.__version__,'task':model.task,'output_format':'yolov8_raw' if raw else 'yolo26_end2end',
              'branch':'one_to_many_topk' if args.raw_topk else ('one_to_many_full' if raw else 'one_to_one'),
              'input_size':[args.width,args.height],'labels':labels,'head_type':model_name,'outputs':outputs,
              'weights_sha256':hashlib.sha256(checkpoint.read_bytes()).hexdigest(),
              'onnx_sha256':hashlib.sha256(exported.read_bytes()).hexdigest(),
              'note':'Model identity and class order only; this manifest does not certify team game-piece accuracy.'}
    if args.build_engine:
        engine=exported.with_suffix('.engine')
        subprocess.run([str(ROOT/'scripts'/'build_engine.sh'),str(exported),str(engine)],check=True)
        metadata['engine_sha256']=hashlib.sha256(engine.read_bytes()).hexdigest()
        metadata['model_path']=str(engine)
    else: metadata['model_path']=str(exported)
    path=exported.with_suffix('.json');path.write_text(json.dumps(metadata,indent=2)+'\n')
    print(json.dumps({'manifest':str(path),'model_path':metadata['model_path'],'outputs':outputs},indent=2))


if __name__=='__main__': main()
