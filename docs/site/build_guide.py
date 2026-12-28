"""Build smooth navigation references from airway-local waypoint coordinates (mm).

Run with Python 3, NumPy, SciPy and Open3D. The optimizer never changes the
airway or either endpoint. It estimates clearance for straight sections too.
The result is a steering reference, not a certificate of physical reachability.
"""
import argparse
import json
import os
from pathlib import Path

for var in ("OPENBLAS_NUM_THREADS", "MKL_NUM_THREADS", "OMP_NUM_THREADS"):
    os.environ[var] = "1"

import numpy as np
import open3d as o3d
from scipy.optimize import minimize
from scipy.sparse import csr_matrix


def lengths(points):
    return np.r_[0., np.cumsum(np.linalg.norm(np.diff(points, axis=0), axis=1))]


def resample(points):
    s = lengths(points)
    t = np.linspace(0, s[-1], round(s[-1] / 1.55) + 1)
    return np.column_stack([np.interp(t, s, p) for p in points.T])


def distances(scene, p):
    out = scene.compute_closest_points(o3d.core.Tensor(p.astype(np.float32)), nthreads=3)
    v = p - out["points"].numpy()
    d = np.linalg.norm(v, axis=1)
    return d, v / np.maximum(1e-8, d[:, None])


def build(routes, scene):
    parts = [resample(np.asarray(r)) for r in routes]
    source = np.vstack(parts)
    count = len(source)
    ranges = np.split(np.arange(count), np.cumsum([len(r) for r in parts])[:-1])
    ends = np.ravel([[ids[0], ids[-1]] for ids in ranges])
    remain = np.concatenate([lengths(p[::-1])[::-1] for p in parts])

    def diff(n, weights):
        idx = np.concatenate([ids[:len(ids) - n] for ids in ranges])
        rows = np.repeat(np.arange(len(idx)), len(weights))
        cols = (idx[:, None] + np.arange(len(weights))).ravel()
        return csr_matrix((np.tile(weights, len(idx)), (rows, cols)), shape=(len(idx), count))

    first = diff(1, [-1, 1])
    second = diff(2, [1, -2, 1])
    speed = np.linalg.norm(first @ source, axis=1)
    # Sample the two end sections and the intervening chamber along chords.
    # The 5-index span corresponds to a nominal 7.75 mm straight connector.
    probes = []
    for span, fractions in ((0, [0]), (1, [.5]), (5, [.25, .5, .75])):
        i = np.concatenate([ids[:len(ids) - span] for ids in ranges])
        for a in fractions:
            probes.append((i, i + span, np.full(len(i), a), span))
    i, j, alpha = [np.concatenate([pr[k] for pr in probes]) for k in range(3)]
    rows = np.arange(len(i))
    sampler = csr_matrix((np.r_[1 - alpha, alpha], (np.r_[rows, rows], np.r_[i, j])),
                         shape=(len(i), count))
    remaining = sampler @ remain
    # Last few mm may terminate directly on a blind wall. Do not move the
    # target to make such a branch appear reachable. Prefer the lumen up to it.
    active = (remaining >= 2.9) & (((j - i) < 5) | (remain[j] >= 2.9))
    sampler = sampler[active]
    remaining = remaining[active]
    margin = np.clip((remaining - 3) / 14, 0., 1.)
    preference = 2.03 + .32 * margin

    def loss(values, hard, curvature):
        p = values.reshape(-1, 3)
        v = first @ p
        speed_now = np.linalg.norm(v, axis=1)
        err = speed_now - speed
        weight = 3.
        cost = weight * (err @ err)
        grad = weight * (first.T @ (v * (err / np.maximum(speed_now, .001))[:, None]))
        u = second @ p
        size = np.linalg.norm(u, axis=1)
        bend = np.maximum(0., size - .167)
        cost += 8 * np.sum(u * u) + curvature * (bend @ bend)
        grad += second.T @ (u * (8 + curvature * bend / np.maximum(size, .001))[:, None])
        dev = p - source
        cost += .016 * np.sum(dev * dev)
        grad += .016 * dev
        d, normal = distances(scene, sampler @ p)
        deficit = np.minimum(d - preference, 0.)
        limit = np.minimum(d - 1.89, 0.)
        cost += .24 * (deficit @ deficit) + hard * (limit @ limit)
        grad += sampler.T @ ((.24 * deficit + hard * limit)[:, None] * normal)
        grad[ends] = 0.
        return cost / 2, grad.ravel()

    values = source.ravel().copy()
    for hard, curvature, n in ((2., 2., 90), (12., 8., 80), (45., 8., 65)):
        fit = minimize(loss, values, args=(hard, curvature), jac=True, method="L-BFGS-B",
                       options={"maxiter": n, "maxcor": 7, "ftol": 1e-10})
        values = fit.x
        print("clearance weight", hard, "iterations", fit.nit, "loss", round(fit.fun, 2), flush=True)
    p = values.reshape(-1, 3)
    p[ends] = source[ends]
    return [np.round(p[idx], 4).tolist() for idx in ranges]


def main():
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("--site", type=Path, default=Path(__file__).resolve().parent)
    ap.add_argument("--out", type=Path)
    args = ap.parse_args()
    routes = json.loads((args.site / "assets/routes3d.json").read_text(encoding="utf-8"))
    mesh = o3d.io.read_triangle_mesh(str(args.site / "sim/part/bronchus.stl"))
    if not mesh.has_triangles():
        raise RuntimeError("Missing airway mesh")
    scene = o3d.t.geometry.RaycastingScene(nthreads=3)
    scene.add_triangles(o3d.t.geometry.TriangleMesh.from_legacy(mesh))
    result = build(routes, scene)
    for before, after in zip(routes, result):
        assert before[0] == after[0] and before[-1] == after[-1]
    path = args.out or args.site / "assets/guide.json"
    path.write_bytes((json.dumps(result, separators=(",", ":"), allow_nan=False) + "\n").encode())
    print(len(result), "steering references", flush=True)


if __name__ == "__main__":
    main()
