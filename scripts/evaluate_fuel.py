#!/usr/bin/env python3
"""Desktop or target detector check using deployment pre/postprocessing and a fixed threshold."""
import argparse
import hashlib
import json
from pathlib import Path
import sys
import time

import cv2
import numpy as np

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
from custom_vision.objects import _RGBTensorPacker, letterbox, decode_yolo_output
from custom_vision.fuel_data import labels
OUTPUT = ROOT/'data/public-fuel'


def iou(a, b):
    common = max(0, min(a[2],b[2])-max(a[0],b[0])) * max(0, min(a[3],b[3])-max(a[1],b[1]))
    return common / max(1e-9,(a[2]-a[0])*(a[3]-a[1])+(b[2]-b[0])*(b[3]-b[1])-common)


def evaluate(predictions, truth):
    # Each box can contribute exactly once. Count false positives even on empty frames.
    free = list(truth)
    hits, false = 0, 0
    for d in sorted(predictions, key=lambda x:x['confidence'],reverse=True):
        scores = [iou(d['bbox_xyxy'], b) for b in free]
        if scores and max(scores)>=.5:
            hits += 1
            free.pop(scores.index(max(scores)))
        else:
            false += 1
    return [hits, false, len(free)]


def distractors():
    # Counterexamples only. These do not estimate a real false alarm rate.
    rng = np.random.default_rng(1086)
    for i in range(32):
        img = rng.normal(80,10,(600,800,1)).clip(0,255).astype(np.uint8).repeat(3,axis=2)
        c = (int(rng.integers(12,35)),int(rng.integers(190,235)),247)
        x,y = map(int,rng.integers(100,500,2))
        group = ('empty','tape','square','flat_yellow_disc')[i%4]
        if group=='tape':
            cv2.line(img,(0,y),(799,int(y/2)),c,28)
        if group=='square':
            cv2.rectangle(img,(x-43,y-43),(x+43,y+43),c,-1)
        if group=='flat_yellow_disc':
            cv2.circle(img,(x,y),48,c,-1,cv2.LINE_AA)
        yield group,img


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--model', type=Path, default=ROOT/'models/public-fuel/best.onnx')
    parser.add_argument('--data', type=Path, default=OUTPUT)
    parser.add_argument('--engine',type=Path,help='Run a trusted local Jetson engine instead of ORT')
    parser.add_argument('--threshold', type=float, default=.5)
    parser.add_argument('--report', type=Path)
    args = parser.parse_args()
    info = json.loads(args.model.with_suffix('.json').read_text())
    fingerprint = hashlib.sha256(args.model.read_bytes()).hexdigest()
    if info['labels']!=['fuel'] or info['onnx_sha256']!=fingerprint:
        raise ValueError("Model digest or class mismatch")
    timings = []
    cv2.setNumThreads(1)
    if args.engine:
        from custom_vision.objects import ObjectPipeline
        engine_hash = hashlib.sha256(args.engine.read_bytes()).hexdigest()
        runtime = "TensorRT on device"
        settings = {k:info[k] for k in ("labels","task","input_size","output_format")}
        detector = ObjectPipeline(dict(settings,backend="tensorrt",model_path=str(args.engine),
                                       confidence_threshold=args.threshold,max_detections=12))
        infer = detector.process
    else:
        import onnxruntime as ort
        engine_hash = None
        runtime = 'ONNX Runtime CPU, 4 threads'
        options=ort.SessionOptions()
        options.intra_op_num_threads=4
        session=ort.InferenceSession(str(args.model),options,providers=['CPUExecutionProvider'])
        inp=session.get_inputs()[0]
        packer=_RGBTensorPacker(info['input_size'],np.float32)

        def infer(image):
            padded,transform=letterbox(image,info['input_size'])
            outputs=session.run(None,{inp.name:packer.pack(padded)})
            return decode_yolo_output(outputs[0],info['labels'],transform,args.threshold,
                                      max_detections=12,output_format=info['output_format'])

    def run(image):
        start=time.perf_counter_ns()
        detections=infer(image)
        timings.append((time.perf_counter_ns()-start)/1e6)
        return detections

    for _ in range(3):
        run(np.full((600,800,3),114,np.uint8))
    timings.clear()
    results=[]
    strata={}
    for image in (args.data/'val.txt').read_text().splitlines():
        path=args.data/image
        bgr=cv2.imread(str(path))
        h,w=bgr.shape[:2]
        truth=[[(x-a/2)*w,(y-b/2)*h,(x+a/2)*w,(y+b/2)*h] for x,y,a,b in
               labels((args.data/'labels/val'/f'{path.stem}.txt').read_text())]
        predictions=run(bgr)
        tally=evaluate(predictions,truth)
        group='empty' if not truth else 'single' if len(truth)==1 else 'multi'
        entry=strata.setdefault(group,dict(images=0,true_positive=0,false_positive=0,false_negative=0))
        entry['images']+=1
        for key,n in zip(('true_positive','false_positive','false_negative'),tally):
            entry[key]+=n
        results.append({'id':path.stem, 'tp_fp_fn':tally, 'image_wh':[w,h],
                        'boxes_xyxy':[[round(float(v),4) for v in d['bbox_xyxy']] for d in predictions],
                        'scores':[round(float(d['confidence']),4) for d in predictions]})
    if not results:
        raise ValueError("Empty validation split")
    counts=np.sum([result['tp_fp_fn'] for result in results],axis=0).tolist()
    negatives={}
    for name, image in distractors():
        data=negatives.setdefault(name,dict(frames=0,frames_with_detections=0))
        data['frames']+=1
        data['frames_with_detections']+=bool(run(image))
    if args.engine:
        detector.close()
    report=dict(model_sha256=fingerprint,engine_sha256=engine_hash,runtime=runtime,threshold=args.threshold,
                iou=.5,validation=dict(images=len(results),true_positive=counts[0],
                false_positive=counts[1],false_negative=counts[2]),synthetic_negatives=negatives,
                warm_pipeline_ms=dict(samples=len(timings),p50=float(np.median(timings)),
                                      p95=float(np.percentile(timings,95))))
    print(json.dumps(report,indent=2))
    report['validation_by_count']=strata
    report['validation_cases']=results
    (args.report or (args.engine.with_suffix('.trt.json') if args.engine else args.model.with_suffix('.evaluation.json'))).write_text(json.dumps(report,indent=2)+'\n')


if __name__=='__main__':
    main()
