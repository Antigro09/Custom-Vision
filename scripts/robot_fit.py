"""Train nonlinear quality-aware robot classifiers from a frozen joint backbone."""

from __future__ import annotations

import json
from dataclasses import dataclass

import numpy as np

from custom_vision.objects import LetterboxTransform, decode_yolo_output
from scripts.compare_joint import counts
from scripts.joint_data import NAMES, digest, local
from scripts.robot_features import LEVELS, widths

REPLAY = ("replay", "restore", "zoom-replay", "zoom-restore")
TRAIN = REPLAY + ("old-mount", "new-mount", "sideline", "rgb", "extra")
MOUNT_DEV = ("old-mount", "new-mount", "jackson")
FIELD_DEV = ("broadcast", "aux")


@dataclass(frozen=True)
class Recipe:
    """Selected on grouped development replays. Fixed before final comparison."""

    width: int = 40
    updates: int = 560
    batch: int = 1600
    drop: float = 0.3
    lr: float = 0.003
    prior: float = 0.30
    power: float = 0.06
    replay: float = 0.40
    mix: float = 0.06
    seed: int = 6019
    taps: tuple = (0, 1, 2, 3, 4)
    quality_start: float = 0.37
    quality_end: float = 0.72
    relative_mix: float = 0.18
    exponent: float = 1.15
    positive: float = 0.88
    density_power: float = 0.28
    color_weight: float = 0.25
    group_power: float = 0.85


def selected(i, taps):
    return np.concatenate([np.repeat(j in taps, c) for j, c in enumerate(widths(i))])


def target_statistics(quality, links):
    """Maximum IoU and effective positive count per labeled object, within a stride."""
    peak = np.zeros(len(quality), np.float32)
    density = np.ones_like(peak)
    for target in np.unique(links[(quality > 0.30) & (links >= 0)]):
        mask = links == target
        peak[mask] = np.max(quality[mask])
        density[mask] = max(1, ((quality[mask] - 0.3).clip(0) / 0.4).sum())
    return peak, density


def batch_rows(item, train, level, seed):
    start, end = np.searchsorted(
        item["idx"], np.cumsum((0,) + LEVELS)[level : level + 2]
    )
    sl = slice(start, end)
    feats = item["p" + str(level)]
    q = item["quality"][sl]
    p = item["raw"][5, sl]
    if not train:
        if len(feats) != LEVELS[level]:
            raise ValueError("Development scoring requires all anchors")
        return feats
    # Independent of the deployment cutoff. Never discard a localized candidate
    # because the original model was unsure about its class.
    take = (q >= 0.23) | (p > 0.00025)
    rng = np.random.default_rng(seed)
    ix = rng.choice(len(q), min(len(q), [54, 35, 22][level]), replace=False)
    take[ix] = True
    take &= item["raw"][4, sl] < 0.25
    peak, density = target_statistics(q, item["assignment"][sl])
    # Every fit sample uses the same feature precision. Keep dense float32
    # inputs for independent preview vs exported-graph checks only.
    return feats[take].astype(np.float16, copy=False), np.stack(
        (p[take], q[take], peak[take], density[take]), axis=1
    )


def entries(dest, name):
    folder = dest / name
    for r in json.loads((folder / "index.json").read_text()):
        path = local(folder, r["file"])
        if digest(path) != r["sha256"]:
            raise ValueError(f"Damaged feature cache: {path}")
        yield path, r


def data(dest, names, *, train):
    frames = []
    groups = {}
    for name in names:
        for p, r in entries(dest, name):
            if not train and r["view"] != 0:
                continue
            with np.load(p, allow_pickle=False) as item:
                owner = r["group"]
                if not train:
                    x = [batch_rows(item, False, i, 0) for i in range(3)]
                    t = LetterboxTransform(**json.loads(str(item["trans"])))
                    frames.append((owner, x, item["raw"], t, item["truth"].tolist()))
                    continue
                bucket = groups.setdefault(owner, [[] for _ in LEVELS])
                for i, lv in enumerate(bucket):
                    lv.append(
                        batch_rows(
                            item, True, i, int(p.stem[:7], 16) + r["view"] * 31 + i
                        )
                    )
    if not train:
        return frames
    return {
        group: [
            tuple(np.concatenate(z) for z in zip(*level, strict=True))
            for level in parts
        ]
        for group, parts in groups.items()
    }


def pool(groups, level, recipe, index, broad, exclude):
    """Build either the broad replay or the onboard-focused training pool."""
    import torch

    examples = []
    weights = []
    for group, levels in groups.items():
        if (group in (*REPLAY, "extra-replay")) != broad or group in exclude:
            continue
        x, values = levels[level]
        # Downweight a set of visually similar frames from one Charged Up view.
        coef = recipe.color_weight if group == "zetko-frc-robot-pov-2023" else 1.0
        if not broad:
            coef *= float(len(x) / 40000) ** (recipe.group_power - 1.0)
        weights.append(np.full(len(x), coef, np.float32))
        examples.append((x, values))
    if not examples:
        raise ValueError("Empty training pool")
    a, z = [np.concatenate(u) for u in zip(*examples, strict=True)]
    feats = torch.from_numpy(np.ascontiguousarray(a[:, index])).float()
    p, q, peak, density = torch.from_numpy(z).unbind(1)
    # Blend absolute localization quality with the best available box for
    # this target. Even the best box needs credible overlap to earn credit.
    y = (
        (q - recipe.quality_start) / (recipe.quality_end - recipe.quality_start)
    ).clamp(0, 1) ** recipe.exponent
    relative = (
        ((q - peak + 0.2) / 0.2).clamp(0, 1)
        * (peak / 0.68).clamp(0, 1)
        * (q / 0.48).clamp(0, 1)
    )
    y = y * (1 - recipe.relative_mix) + relative * recipe.relative_mix
    weight = torch.from_numpy(np.concatenate(weights))
    factor = 1.0 if broad else recipe.positive
    # Targets with many good anchors should not dominate partial views.
    weight = weight * torch.where(
        q >= 0.4, factor * (6 / density) ** recipe.density_power, 1.0
    )
    y = y * (1.55 * p.clamp(min=1e-6).pow(recipe.power)).clamp(max=0.95)
    if broad:
        y = y * (1 - recipe.mix) + p * recipe.mix
    return (
        feats,
        torch.logit(p.clamp(1e-7, 1 - 1e-7)) * recipe.prior,
        y,
        weight / weight.mean(),
    )


def fit_level(groups, level, recipe, exclude=()):
    import torch
    from torch import nn
    from torch.nn import functional as F

    torch.manual_seed(recipe.seed + level)
    index = selected(level, recipe.taps)
    chunks = [
        pool(groups, level, recipe, index, broad, exclude) for broad in (True, False)
    ]
    # Normalize on training only. Fold normalization into the first 1x1 at export.
    feat = torch.cat([c[0] for c in chunks])
    sigma, mu = torch.std_mean(feat[::7], dim=0)
    sigma = sigma.clamp(min=0.12)
    for x, _, _, _ in chunks:
        x.sub_(mu).div_(sigma)
    net = nn.Sequential(
        nn.Linear(len(mu), recipe.width),
        nn.SiLU(),
        nn.Dropout(recipe.drop),
        nn.Linear(recipe.width, 1),
    )
    nn.init.constant_(net[-1].bias, 0.0)
    opt = torch.optim.AdamW(net.parameters(), lr=recipe.lr, weight_decay=0.018)
    schedule = torch.optim.lr_scheduler.OneCycleLR(
        opt, recipe.lr, total_steps=recipe.updates, pct_start=0.13
    )
    counts_by_pool = (
        round(recipe.replay * recipe.batch),
        recipe.batch - round(recipe.replay * recipe.batch),
    )
    for _ in range(recipe.updates):
        sampled = []
        for (x, prior, y, weight), n in zip(chunks, counts_by_pool, strict=True):
            ix = torch.randint(len(x), (n,))
            sampled.append((x.index_select(0, ix), prior[ix], y[ix], weight[ix]))
        bx, bp, by, bw = (torch.cat(el) for el in zip(*sampled, strict=True))
        pred = bp + net(bx).squeeze(1)
        loss = F.binary_cross_entropy_with_logits(pred, by, reduction="none")
        opt.zero_grad(set_to_none=True)
        (bw * loss).mean().backward()
        opt.step()
        schedule.step()
    with torch.no_grad():
        first = net[0].weight / sigma
        bias = net[0].bias - first @ mu
        values = (first, bias, net[-1].weight, net[-1].bias)
        return {
            f"p{level}_{k}": v.cpu().numpy()
            for k, v in zip(("w", "b", "v", "c"), values, strict=True)
        }


def fit(groups, recipe, exclude=()):
    model = {
        "prior": np.full(3, recipe.prior, np.float32),
        "taps": np.array(recipe.taps, np.int64),
    }
    for i in range(3):
        model.update(fit_level(groups, i, recipe, exclude))
    if not all(np.isfinite(v).all() for v in model.values()):
        raise ValueError("Nonfinite weights")
    return model


def corrections(model, features):
    out = []
    for i, x in enumerate(features):
        w, b, v, c = (model[f"p{i}_{k}"] for k in ("w", "b", "v", "c"))
        idx = selected(i, model["taps"])
        z = x.astype(np.float32)
        if not idx.all():
            z = z[:, idx]
        h = z @ w.T + b
        h = h / (1 + np.exp(np.clip(-h, -80, 80)))
        out.append((h @ v.T + c).ravel())
    return np.concatenate(out)


def prior_weights(parent):
    """Use logits from the original Conv. Inverting a saturated probability loses information."""
    from onnx import numpy_helper

    from scripts.train_mounted import HEADS

    params = {p.name: p for p in parent.graph.initializer}
    return [
        (
            numpy_helper.to_array(params[name + ".weight"])[1, :, 0, 0],
            numpy_helper.to_array(params[name + ".bias"])[1],
        )
        for name in HEADS
    ]


def original_logits(features, coefficients):
    result = []
    for i, (x, (w, b)) in enumerate(zip(features, coefficients, strict=True)):
        start = sum(widths(i)[:2])
        result.append(x[:, start : start + 64].astype(np.float32) @ w + b)
    return np.concatenate(result)


def predict(model, frames, exclude=(), *, coefficients=None):
    rows = []
    for g, features, raw, t, truth in frames:
        if g in exclude:
            continue
        if coefficients is None:
            from scripts.train_mounted import BASE, parent

            coefficients = prior_weights(parent(BASE))
        prior = original_logits(features, coefficients)
        score = prior * np.repeat(model["prior"], LEVELS) + corrections(model, features)
        rows.append((g, t, truth, raw, score))
    return rows


def guarded_output(raw, score, bias=(0, 0, 0)):
    """Predict the exported [1,6,5376] tensor for grouped development scoring."""
    robot = score + np.repeat(bias, LEVELS)
    pred = raw.copy()
    pred[5] = np.where(raw[4] >= 0.25, raw[5], 1 / (1 + np.exp(-robot.clip(-80, 80))))
    return pred[None]


def decoded(row, bias=(0, 0, 0)):
    _, t, truth, raw, score = row
    hits = decode_yolo_output(guarded_output(raw, score, bias), NAMES, t, 0.25, 0.45)
    return counts(
        truth,
        [h for h in hits if h["label"] == "robot"],
        (t.original_height, t.original_width),
    )
