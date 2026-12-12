"""Make an ONNX TTS model bit-for-bit deterministic.

Why
---
sherpa-onnx feeds Kokoro/VITS models only `tokens`, `style`/`sid` and `speed`; all
stochasticity lives *inside* the ONNX graph as `RandomNormalLike` /
`RandomUniformLike` nodes (the ISTFTNet sine-source module). Those nodes carry
no `seed`, so ONNX Runtime draws fresh noise on every Run: two calls with the
same text produce waveforms with correlation ~0 and lengths differing by tens
of samples (measured; see eval_report.json "determinism").

Adding a `seed` attribute is NOT enough: ORT seeds its process-wide generator
once and keeps advancing it, so each Run depends on how many Runs preceded it.
The robust fix is to replace the random nodes by deterministic pseudo-random
sub-graphs that depend only on the tensor index:

  * RandomUniformLike  (1, 9)  -> fixed harmonic phases frac(j * phi), phi = golden
    ratio conjugate. Any fixed phase set is a valid draw; the model was trained
    with random phases and the fundamental channel is zeroed downstream anyway.
  * RandomNormalLike   (1, T, 9) -> white pseudo-noise from a position hash,
    u_i = frac(sin(k * A_i) * B_i), g = 2 * (u1 + u2 + u3 - 1.5)  (Irwin-Hall,
    unit variance, same mean/std as the randn it replaces), k = flat sample index.

Usage
-----
    python fix_seed.py                       # every model in TARGETS -> <stem>.det.onnx
    python fix_seed.py path/to/model.onnx    # one model

The original file is never modified.
"""
import os
import sys
import time

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, "libs"))
import onnx  # noqa: E402
from onnx import helper, numpy_helper  # noqa: E402

RANDOM_OPS = {"RandomNormalLike", "RandomUniformLike", "RandomNormal", "RandomUniform"}
PHI = 0.6180339887498949  # golden ratio conjugate: frac(j*phi) is low-discrepancy on [0,1)

TARGETS = [
    os.path.join(HERE, "models", "kokoro-multi-lang-v1_1", "model.onnx"),
    os.path.join(HERE, "models", "vits-zh-hf-fanchen-C", "vits-zh-hf-fanchen-C.onnx"),
]


def _const(name, arr):
    return helper.make_node("Constant", [], [name], value=numpy_helper.from_array(arr, name), name=name + "_node")


def phases_like(x_name, y_name, name, rank):
    """Replace RandomUniformLike(x) by zeros_like(x) + fixed phases on the last axis."""
    tag = name.replace("/", "_")
    nodes = [
        helper.make_node("Shape", [x_name], [tag + "_shape"], name=tag + "_shape_node"),
        helper.make_node("ConstantOfShape", [tag + "_shape"], [tag + "_zeros"], name=tag + "_zeros_node"),
    ]
    # phases vector broadcast against the last axis: shape (1, ..., 1, 9)
    ph = [0.0] + [(j * PHI) % 1.0 for j in range(1, 9)]
    arr = np.asarray(ph, np.float32).reshape((1,) * (rank - 1) + (9,))
    nodes.append(_const(tag + "_phases", arr))
    nodes.append(helper.make_node("Add", [tag + "_zeros", tag + "_phases"], [y_name], name=tag + "_add"))
    return nodes


def noise_like(x_name, y_name, name):
    """Replace RandomNormalLike(x) by a deterministic unit-variance white hash of the same shape."""
    t = name.replace("/", "_")
    f64 = onnx.TensorProto.DOUBLE
    nodes = [
        helper.make_node("Shape", [x_name], [t + "_shape"], name=t + "_shape_node"),
        helper.make_node("ReduceProd", [t + "_shape"], [t + "_numel"], keepdims=0, name=t + "_numel_node"),
        _const(t + "_zero", np.array(0, np.int64)),
        _const(t + "_one", np.array(1, np.int64)),
        helper.make_node("Range", [t + "_zero", t + "_numel", t + "_one"], [t + "_idx"], name=t + "_range"),
        helper.make_node("Cast", [t + "_idx"], [t + "_k"], to=f64, name=t + "_cast"),
        _const(t + "_koff", np.array(1.0, np.float64)),
        helper.make_node("Add", [t + "_k", t + "_koff"], [t + "_k1"], name=t + "_koff_add"),
    ]
    acc = None
    for i, (a, b) in enumerate(((12.9898, 43758.5453), (78.233, 12543.123), (39.3468, 9631.7145))):
        nodes += [
            _const(t + f"_a{i}", np.array(a, np.float64)),
            helper.make_node("Mul", [t + "_k1", t + f"_a{i}"], [t + f"_ka{i}"], name=t + f"_mul_a{i}"),
            helper.make_node("Sin", [t + f"_ka{i}"], [t + f"_sin{i}"], name=t + f"_sin_node{i}"),
            _const(t + f"_b{i}", np.array(b, np.float64)),
            helper.make_node("Mul", [t + f"_sin{i}", t + f"_b{i}"], [t + f"_sb{i}"], name=t + f"_mul_b{i}"),
            # ORT only accepts fmod=1 for floats (C-style, sign of the dividend);
            # x - floor(x) then maps the result into [0, 1).
            helper.make_node("Floor", [t + f"_sb{i}"], [t + f"_fl{i}"], name=t + f"_floor{i}"),
            helper.make_node("Sub", [t + f"_sb{i}", t + f"_fl{i}"], [t + f"_u{i}"], name=t + f"_frac{i}"),
        ]
        if acc is None:
            acc = t + "_u0"
        else:
            nodes.append(helper.make_node("Add", [acc, t + f"_u{i}"], [t + f"_sum{i}"], name=t + f"_sum_node{i}"))
            acc = t + f"_sum{i}"
    nodes += [
        _const(t + "_shift", np.array(-1.5, np.float64)),
        helper.make_node("Add", [acc, t + "_shift"], [t + "_g0"], name=t + "_shift_add"),
        _const(t + "_scale", np.array(2.0, np.float64)),
        helper.make_node("Mul", [t + "_g0", t + "_scale"], [t + "_g"], name=t + "_scale_mul"),
        helper.make_node("Cast", [t + "_g"], [t + "_g32"], to=onnx.TensorProto.FLOAT, name=t + "_cast32"),
        helper.make_node("Reshape", [t + "_g32", t + "_shape"], [y_name], name=t + "_reshape"),
    ]
    return nodes


def fix(src, rank_hint=3):
    stem, ext = os.path.splitext(src)
    dst = stem + ".det" + ext
    t0 = time.time()
    m = onnx.load(src)
    g = m.graph
    # infer tensor ranks with shape inference so the phase broadcast has the right rank
    inferred = onnx.shape_inference.infer_shapes(m)
    rank_of = {}
    for vi in list(inferred.graph.value_info) + list(inferred.graph.output):
        if vi.type.tensor_type.shape.dim:
            rank_of[vi.name] = len(vi.type.tensor_type.shape.dim)
    new_nodes = []
    n_rep = 0
    for node in g.node:
        if node.op_type not in RANDOM_OPS:
            new_nodes.append(node)
            continue
        x, y = node.input[0], node.output[0]
        rank = rank_of.get(x, rank_hint)
        if node.op_type.startswith("RandomUniform"):
            new_nodes.extend(phases_like(x, y, node.name, rank))
        else:
            new_nodes.extend(noise_like(x, y, node.name))
        n_rep += 1
    if n_rep == 0:
        print(f"{os.path.basename(src)}: no random ops found, nothing to do")
        return None
    del g.node[:]
    g.node.extend(new_nodes)
    onnx.checker.check_model(m)
    onnx.save(m, dst)
    print(f"{os.path.basename(src)}: replaced {n_rep} random ops -> {os.path.basename(dst)} ({time.time()-t0:.0f}s)")
    return dst


if __name__ == "__main__":
    targets = sys.argv[1:] or [t for t in TARGETS if os.path.exists(t)]
    for t in targets:
        fix(t)
