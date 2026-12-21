"""Pack a robot-only residual into the existing joint ONNX detector."""

from __future__ import annotations

import numpy as np

from scripts.robot_features import LEVELS, taps, widths
from scripts.robot_fit import selected
from scripts.train_mounted import HEADS, guard_nodes


def validate(weights):
    """Do not allow a substituted classifier or new output layout at replay time."""
    want = {"prior", "taps"} | {f"p{i}_{key}" for i in range(3) for key in "wbvc"}
    if set(weights) != want:
        raise ValueError("Incomplete or unexpected robot weights")
    parts = weights["taps"]
    if (
        parts.dtype != np.int64
        or parts.ndim != 1
        or 2 not in parts
        or not np.array_equal(parts, np.unique(parts))
        or parts.min() < 0
        or parts.max() >= len(widths(0))
    ):
        raise ValueError("Invalid feature selection")
    shapes = {"prior": (3,)}
    for level in range(len(LEVELS)):
        w = weights[f"p{level}_w"]
        if w.ndim != 2 or not 1 <= len(w) <= 512:
            raise ValueError("Unexpected projection dimensions")
        for k, shape in zip(
            "wbvc",
            [(len(w), int(selected(level, parts).sum())), (len(w),), (1, len(w)), (1,)],
            strict=True,
        ):
            shapes[f"p{level}_{k}"] = shape
    for k, shape in shapes.items():
        arr = weights[k]
        if arr.dtype != np.float32 or arr.shape != shape or not np.isfinite(arr).all():
            raise ValueError(f"Bad robot parameter {k}")


def combine(heads, coefficients, offsets):
    """Fuse weighted logits into two convolutions at each stride, before the sigmoid."""
    if not heads:
        raise ValueError("No fitted classifier")
    for w in heads:
        validate(w)
    taps = np.unique(np.concatenate([w["taps"] for w in heads]))
    gain = np.array(coefficients, np.float32)
    shift = np.array(offsets, np.float32)
    if gain.ndim == 1:
        gain = np.repeat(gain[:, None], 3, axis=1)
    if (
        gain.shape != (len(heads), 3)
        or shift.shape != (3,)
        or np.any(gain < 0)
        or not np.allclose(gain.sum(axis=0), 1.0)
    ):
        raise ValueError(
            "Expected a convex combination for each stride and three offsets"
        )
    result = {
        "taps": taps,
        "prior": (np.stack([w["prior"] for w in heads]) * gain).sum(axis=0),
    }
    for i in range(3):
        union = selected(i, taps)
        matrices = []
        biases = []
        mix = []
        shift_i = shift[i : i + 1].copy()
        for weights, g in zip(heads, gain[:, i], strict=True):
            if g == 0:
                continue
            w, b, v, c = (weights[f"p{i}_{k}"] for k in "wbvc")
            all_w = np.zeros((len(w), union.sum()), np.float32)
            all_w[:, selected(i, weights["taps"])[union]] = w
            matrices.append(all_w)
            biases.append(b)
            mix.append(v * g)
            shift_i += c * g
        result.update(
            {
                f"p{i}_w": np.vstack(matrices),
                f"p{i}_b": np.concatenate(biases),
                f"p{i}_v": np.hstack(mix),
                f"p{i}_c": shift_i,
            }
        )
    validate(result)
    return result


def with_prior(params, weights, i):
    """SiLU(x) - SiLU(-x) = x. Carry the original robot logit in two hidden channels."""
    from onnx import numpy_helper

    w, b, v, c = (weights[f"p{i}_{k}"] for k in "wbvc")
    head = HEADS[i]
    coef = numpy_helper.to_array(params[head + ".weight"])
    bias = numpy_helper.to_array(params[head + ".bias"])
    if coef.shape != (2, 64, 1, 1) or bias.shape != (2,):
        raise ValueError(f"Unexpected parent head {head}")
    lookup = np.flatnonzero(selected(i, weights["taps"]))
    prior = np.zeros((2, w.shape[1]), np.float32)
    start = sum(widths(i)[:2])
    prior[0, (lookup >= start) & (lookup < start + 64)] = coef[1, :, 0, 0]
    prior[1] = -prior[0]
    a = weights["prior"][i]
    return (
        np.vstack((w, prior))[:, :, None, None],
        np.concatenate([b, [bias[1], -bias[1]]]),
        np.hstack((v, np.array([[a, -a]], np.float32)))[:, :, None, None],
        c,
    )


def apply_head(model, weights):
    """Keep original geometry, both original filters and the two-class tensor contract."""
    from onnx import helper, numpy_helper

    validate(weights)
    params = {p.name: p for p in model.graph.initializer}
    last = model.graph.node.pop()
    if last.name != "/model.23/Concat_3" or len(last.input) != 2:
        raise ValueError("Unexpected joint output")

    def node(op, args, name, **kw):
        model.graph.node.append(helper.make_node(op, args, [name], name=name, **kw))
        return name

    def init(key, value):
        model.graph.initializer.append(numpy_helper.from_array(value, name=key))
        return key

    results = []
    flat = init("v5.flat", np.array([1, 1, -1], np.int64))
    for i in range(3):
        prefix = f"v5.p{i}."
        features = taps(model, i)
        inputs = [features[j] for j in weights["taps"]]
        x = (
            node("Concat", inputs, prefix + "input", axis=1)
            if len(inputs) > 1
            else inputs[0]
        )
        w, b, v, c = [
            init(prefix + k, p)
            for k, p in zip("wbvc", with_prior(params, weights, i), strict=True)
        ]
        z = node("Conv", [x, w, b], prefix + "projection", kernel_shape=[1, 1])
        y = node("Sigmoid", [z], prefix + "sigma")
        h = node("Mul", [z, y], prefix + "silu")
        raw = node("Conv", [h, v, c], prefix + "logit", kernel_shape=[1, 1])
        results.append(node("Reshape", [raw, flat], prefix + "flatten"))
    scores = node("Concat", results, "v5.logits", axis=2)
    robot = node("Sigmoid", [scores], "v5.robot")
    guarded = node("Concat", [last.input[1], robot], "v5.classes", axis=1)
    model.graph.node.extend(guard_nodes(guarded))
    last.input[1:] = ["v2_fuel", "selected_robot"]
    model.graph.node.append(last)
    return model
