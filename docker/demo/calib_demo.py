#!/usr/bin/env python3
"""Headless version of scripts/convertTXT2NP.py + scripts/rotorlidar.py.

Usage: calib_demo.py <rotlidar.txt> <out_dir>

1. TXT -> NPZ (as convertTXT2NP.py).
2. On the first DEMO_ROWS rows (default 500000, as rotorlidar.py): save the PCD with the
   initial mounting guess, run pyCalib.Calib(init, data, 1, 1.0) and
   pyCalib.Calib_reweight(init, data, 1, 2.0) and save the calibrated PCDs.
3. Plots the normal histograms written by Calib_reweight with rotorlidar.py's own
   visualize_normal_distribution().
4. Quality check: per-voxel plane-fit MSE (smallest covariance eigenvalue) of the
   assembled panoramic cloud for each parameter set. PASS if both calibrations
   lower it with respect to the initial guess.
"""
import math
import os
import runpy
import sys
import time

import numpy as np

REPO = os.path.abspath(os.path.join(os.path.dirname(os.path.realpath(__file__)), "..", ".."))
# rotorlidar.py appends <ws>/devel/lib to sys.path and imports pyCalib; run it as a module
# (not as __main__) to reuse its helpers without its hard-coded main().
UPSTREAM = runpy.run_path(os.path.join(REPO, "scripts", "rotorlidar.py"), run_name="rotorlidar")
pyCalib = UPSTREAM["pyCalib"]
visualize_normal_distribution = UPSTREAM["visualize_normal_distribution"]


def project(params, data):
    """Numpy copy of pyCalib.ProjectionUsingCalibParam (Rz(motor) * (R(yaw,pitch,roll) p + t))."""
    yaw, pitch, roll = params[0], params[1], params[2]
    cz, sz = math.cos(yaw), math.sin(yaw)
    cy, sy = math.cos(pitch), math.sin(pitch)
    cx, sx = math.cos(roll), math.sin(roll)
    rz = np.array([[cz, -sz, 0], [sz, cz, 0], [0, 0, 1]])
    ry = np.array([[cy, 0, sy], [0, 1, 0], [-sy, 0, cy]])
    rx = np.array([[1, 0, 0], [0, cx, -sx], [0, sx, cx]])
    p = data[:, 3:6] @ (rz @ ry @ rx).T + np.asarray(params[3:6])
    a = data[:, 7]
    c, s = np.cos(a), np.sin(a)
    return np.column_stack((c * p[:, 0] - s * p[:, 1], s * p[:, 0] + c * p[:, 1], p[:, 2]))


def plane_mse(pts, voxel=0.5, min_pts=30):
    """Mean over voxels of the mean squared point-to-best-plane distance."""
    keys = np.floor(pts / voxel).astype(np.int64)
    _, inv, counts = np.unique(keys, axis=0, return_inverse=True, return_counts=True)
    inv = inv.ravel()
    order = np.argsort(inv, kind="stable")
    bounds = np.concatenate(([0], np.cumsum(counts)))
    errs = []
    for v in np.nonzero(counts >= min_pts)[0]:
        q = pts[order[bounds[v]:bounds[v + 1]]]
        q = q - q.mean(axis=0)
        errs.append(np.linalg.eigvalsh(q.T @ q / len(q))[0])
    return float(np.mean(errs)), len(errs)


def main():
    txt, out = sys.argv[1], sys.argv[2]
    rows = int(os.environ.get("DEMO_ROWS", "500000"))
    t0 = time.perf_counter()
    raw = np.loadtxt(txt)
    np.savez(os.path.join(out, "a.npz"), raw)
    print(f"[demo] loaded {raw.shape} from TXT in {time.perf_counter() - t0:.1f} s, saved a.npz")
    data = np.ascontiguousarray(raw[0:rows, :])
    print(f"[demo] using {len(data)} points, motor angle span "
          f"{np.degrees(np.ptp(data[:, 7])):.1f} deg over {np.ptp(data[:, 8]):.1f} s")

    init = [0, -math.radians(60), 0, 0, 0, 0, 0]
    pyCalib.ProjectionUsingCalibParam(os.path.join(out, "a.pcd"), init, data)

    t0 = time.perf_counter()
    calib = pyCalib.Calib(init, data, 1, 1.0)
    t_calib = time.perf_counter() - t0
    pyCalib.ProjectionUsingCalibParam(os.path.join(out, "a_fine.pcd"), calib, data)

    t0 = time.perf_counter()
    rew = pyCalib.Calib_reweight(init, data, 1, 2.0)
    t_rew = time.perf_counter() - t0
    pyCalib.ProjectionUsingCalibParam(os.path.join(out, "a_fine_reweighted.pcd"), rew, data)

    for name, fname in (("before", "normal_vectors_before.txt"), ("after", "normal_vectors_after.txt")):
        path = os.path.join(out, fname)
        if os.path.exists(path):
            normals = np.loadtxt(path)[:, :3]
            visualize_normal_distribution(normals, name, os.path.join(out, f"normals_{name}.png"), name)
            print(f"[demo] {fname}: {len(normals)} normals -> normals_{name}.png")

    def fmt(p):
        return (f"yaw={math.degrees(p[0]):8.3f} pitch={math.degrees(p[1]):8.3f} "
                f"roll={math.degrees(p[2]):8.3f} deg  x={p[3]:+.4f} y={p[4]:+.4f} z={p[5]:+.4f} m  dt={p[6]:+.5f}")

    results = {}
    print("[demo] ---- summary ----")
    for name, p, t in (("initial", init, None), ("Calib", calib, t_calib), ("Calib_reweight", rew, t_rew)):
        mse, nvox = plane_mse(project(p, data))
        results[name] = mse
        tstr = "" if t is None else f"  time={t:.2f} s"
        print(f"[demo] {name:15s} {fmt(p)}  plane-MSE={mse:.3e} m^2 ({nvox} voxels){tstr}")

    finite = all(np.isfinite(calib)) and all(np.isfinite(rew))
    ok = finite and results["Calib"] < results["initial"] and results["Calib_reweight"] < results["initial"]
    print(f"[demo] plane-MSE reduction: Calib x{results['initial'] / results['Calib']:.2f}, "
          f"Calib_reweight x{results['initial'] / results['Calib_reweight']:.2f}")
    print(f"[demo] outputs in {out}")
    print(f"[demo] RESULT: {'PASS' if ok else 'FAIL'}")
    return 0 if ok else 1


if __name__ == "__main__":
    sys.exit(main())
