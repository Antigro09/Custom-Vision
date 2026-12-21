#!/usr/bin/env python3
"""Validate exported candidates against the unpruned head and a color baseline.

All transformed images are derived from validation examples, never extra real trials.
Use the target camera and frozen new sessions for selection before driving.
"""
import argparse
import hashlib
import json
from pathlib import Path

import cv2
import numpy as np
import onnx
import onnxruntime as ort
import yaml

from evaluate_fuel import ROOT, OUTPUT, labels, evaluate, distractors
from custom_vision.objects import ObjectPipeline, _RGBTensorPacker, decode_yolo_output, letterbox


def cases(root):
    for image in (root/"val.txt").read_text().splitlines():
        path = root / image
        bgr = cv2.imread(str(path))
        h, w = bgr.shape[:2]
        truth = np.asarray([[(x-a/2)*w,(y-b/2)*h,(x+a/2)*w,(y+b/2)*h] for x,y,a,b in
                            labels((root/"labels/val"/(path.stem+".txt")).read_text())]).reshape(-1, 4)
        yield "original", bgr, truth
        yield "dark", cv2.convertScaleAbs(bgr, alpha=.5), truth
        yield "blur", cv2.blur(bgr, (11, 1)), truth
        # Half angular size, centered in the same frame to preserve the input scale.
        small = np.full_like(bgr, 92)
        x, y = w//4, h//4
        small[y:y+h//2, x:x+w//2] = cv2.resize(bgr, (w//2,h//2), interpolation=cv2.INTER_AREA)
        yield "half_size", small, (truth * [w//2/w,h//2/h,w//2/w,h//2/h]+[x,y,x,y])
    for group, image in distractors():
        yield "synthetic_negatives", image, []


def predictor(path):
    manifest = json.loads(path.with_suffix(".json").read_text())
    if (hashlib.sha256(path.read_bytes()).hexdigest() != manifest["onnx_sha256"]
            or manifest["branch"] not in ("one_to_many_topk", "one_to_many_full") or manifest["labels"] != ["fuel"]):
        raise ValueError("Expected a verified single-class raw FUEL graph")
    graph = onnx.load(path)
    if manifest["branch"] == "one_to_many_full":
        if any(node.op_type == "TopK" for node in graph.graph.node):
            raise ValueError("Unexpected TopK in full head")
        from scripts.benchmark_clusters import runtime
        return runtime(path, None, 720, False)[0]
    gather = graph.graph.node[-1]
    if gather.op_type != "Gather" or gather.output[0] != "fuel_candidates":
        raise ValueError("Missing export candidate layer")
    graph.graph.output.extend([onnx.helper.make_tensor_value_info(
        gather.input[0], onnx.TensorProto.FLOAT, [1, 5, None])])
    opts = ort.SessionOptions()
    opts.intra_op_num_threads = 4
    session = ort.InferenceSession(graph.SerializeToString(), opts, providers=["CPUExecutionProvider"])
    pack = _RGBTensorPacker(manifest["input_size"], np.float32)
    key = session.get_inputs()[0].name

    def predict(image):
        padded, transform = letterbox(image, manifest["input_size"])
        bounded, raw = session.run(None, {key: pack.pack(padded)})
        # Verify rank, confidence order, and all retained post-NMS detections.
        np.testing.assert_allclose(bounded[0,4], np.sort(raw[0,4])[::-1][:bounded.shape[-1]])
        def decode(arr):
            return decode_yolo_output(arr, ["fuel"], transform, .5,
                                      output_format=manifest["output_format"])
        selected = decode(bounded)
        if selected != decode(raw):
            raise AssertionError("TopK changed at least one decoded detection")
        return selected
    return predict


def report(predict, root):
    aggregates = {}
    for group, image, truth in cases(root):
        predictions = predict(image)
        hits, false, misses = evaluate(predictions, truth)
        row = aggregates.setdefault(group, dict(images=0, tp=0, fp=0, fn=0, alarms=0))
        row["images"] += 1
        row["tp"] += hits
        row["fp"] += false
        row["fn"] += misses
        row["alarms"] += int(false > 0)
    return aggregates


def main():
    cli = argparse.ArgumentParser(description=__doc__)
    cli.add_argument("models", type=Path, nargs="+")
    cli.add_argument("--data", type=Path, default=OUTPUT)
    cli.add_argument("--report", type=Path, default=ROOT/"models/comparison.json")
    args = cli.parse_args()
    settings = yaml.safe_load((ROOT/"config/jetson-track.yaml").read_text())["pipelines"][0]["settings"]
    cv2.setNumThreads(1)
    results = {"hsv": report(ObjectPipeline(dict(settings, group_fuel=False)).process, args.data)}
    for path in args.models:
        results[str(path)] = report(predictor(path), args.data)
    args.report.write_text(json.dumps(results, indent=2)+"\n")
    for key, r in results.items():
        print(key, " ".join(f"{name}={v['tp']}/{v['fp']}/{v['fn']}" for name,v in r.items()))


if __name__ == "__main__":
    main()
