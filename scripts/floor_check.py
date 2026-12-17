#!/usr/bin/env python3
"""Floor check: is the ZED mount (pitch, roll, height) right?

Reads a keyframe folder made by prepare_go2_bag.py (rgb/, depth/*.npy in metres,
poses/*.txt = map <- camera optical frame, camera.yaml). For each frame it puts the
depth on the floor in front of the robot into the map frame, fits a plane, and
reports how far the floor is from z = 0 and how much it tilts along and across the
robot's heading. A right mount gives a flat floor at z = 0 in every frame.

  python3 floor_check.py ~/go2_keyframes/run_2 --mount "0.18 0 0.24 0 0.22 0" --base-height 0.33

Corrections (printed at the end, median over frames):
  floor at +e m      -> camera is believed e m too high: mount z -= e
  floor rises ahead  -> camera looks further down than configured: pitch += atan(slope)
  floor rises to the left -> roll correction, sign printed
"""
import argparse
import math
from pathlib import Path

import numpy as np


def read_camera(folder: Path):
    k = {}
    for line in (folder / "camera.yaml").read_text().splitlines():
        if ":" in line and not line.startswith("#"):
            key, value = line.split(":", 1)
            k[key.strip()] = float(value)
    return k


def floor_points(depth: np.ndarray, cam: dict, T: np.ndarray, stride: int = 4, max_range: float = 3.5):
    """Points of the lower half of the image within max_range, in the map frame."""
    h, w = depth.shape
    v, u = np.mgrid[h // 2:h:stride, 0:w:stride]
    z = depth[h // 2:h:stride, 0:w:stride]
    ok = np.isfinite(z) & (z > 0.3) & (z < max_range)
    u, v, z = u[ok], v[ok], z[ok]
    pts = np.stack([(u - cam["cx"]) * z / cam["fx"], (v - cam["cy"]) * z / cam["fy"], z, np.ones_like(z)])
    return (T @ pts)[:3].T


def fit_plane(p: np.ndarray, iters: int = 200, tol: float = 0.03, rng=np.random.default_rng(0)):
    """RANSAC plane z = a x + b y + c. Returns (a, b, c, inlier fraction) or None."""
    if len(p) < 50:
        return None
    best, best_n = None, 0
    for _ in range(iters):
        s = p[rng.choice(len(p), 3, replace=False)]
        A = np.c_[s[:, :2], np.ones(3)]
        try:
            coef = np.linalg.solve(A, s[:, 2])
        except np.linalg.LinAlgError:
            continue
        n = int(np.sum(np.abs(p[:, :2] @ coef[:2] + coef[2] - p[:, 2]) < tol))
        if n > best_n:
            best, best_n = coef, n
    if best is None:
        return None
    inl = np.abs(p[:, :2] @ best[:2] + best[2] - p[:, 2]) < tol
    coef, *_ = np.linalg.lstsq(np.c_[p[inl, :2], np.ones(inl.sum())], p[inl, 2], rcond=None)
    return (*coef, inl.mean())


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("folder", type=Path)
    ap.add_argument("--mount", default="", help='current ZED_MOUNT "x y z roll pitch yaw"')
    ap.add_argument("--base-height", type=float, default=None)
    ap.add_argument("--band", type=float, default=0.25, help="keep points within this of z = 0 as floor candidates, m")
    args = ap.parse_args()

    cam = read_camera(args.folder)
    rows = []
    for pose_file in sorted((args.folder / "poses").glob("*.txt")):
        T = np.loadtxt(pose_file)
        depth = np.load(args.folder / "depth" / f"{pose_file.stem}.npy")
        p = floor_points(depth, cam, T)
        p = p[np.abs(p[:, 2]) < args.band]
        fit = fit_plane(p)
        if fit is None:
            continue
        a, b, c, frac = fit
        cx, cy, cz = T[:3, 3]
        fwd = T[:3, 2].copy()          # optical z axis = viewing direction
        heading = math.atan2(fwd[1], fwd[0])
        f = np.array([math.cos(heading), math.sin(heading)])
        left = np.array([-f[1], f[0]])
        slope_fwd = float(np.dot([a, b], f))
        slope_left = float(np.dot([a, b], left))
        floor_here = a * cx + b * cy + c   # floor height under the camera
        cam_pitch = math.degrees(math.asin(-fwd[2]))    # downward positive, as configured in the map
        rows.append((pose_file.stem, cz, floor_here, math.degrees(math.atan(slope_fwd)),
                     math.degrees(math.atan(slope_left)), cam_pitch, frac, len(p)))

    if not rows:
        print("no frame had enough floor in view")
        return 1
    print(f"{'frame':>6} {'cam z':>6} {'floor z':>7} {'tilt fwd':>8} {'tilt left':>9} {'cam pitch':>9} {'inliers':>7}")
    for r in rows:
        print(f"{r[0]:>6} {r[1]:6.3f} {r[2]:7.3f} {r[3]:7.2f}° {r[4]:8.2f}° {r[5]:8.2f}° {r[6]:7.2f}")
    arr = np.array([r[1:7] for r in rows], dtype=float)
    med = np.median(arr, axis=0)
    q = np.percentile(arr, [25, 75], axis=0)
    print(f"\n{len(rows)} frames with floor. Median (25-75%):")
    print(f"  camera height in map  {med[0]:.3f} m ({q[0][0]:.3f} to {q[1][0]:.3f})")
    print(f"  floor height in map   {med[1]:+.3f} m ({q[0][1]:+.3f} to {q[1][1]:+.3f})   should be 0")
    print(f"  floor tilt, forward   {med[2]:+.2f} deg ({q[0][2]:+.2f} to {q[1][2]:+.2f})   should be 0")
    print(f"  floor tilt, left      {med[3]:+.2f} deg ({q[0][3]:+.2f} to {q[1][3]:+.2f})   should be 0")
    print(f"  camera pitch (map)    {med[4]:+.2f} deg down")
    if args.mount:
        x, y, z, roll, pitch, yaw = (float(v) for v in args.mount.split())
        new = (x, y, z - med[1], roll - math.radians(med[3]), pitch + math.radians(med[2]), yaw)
        print(f'\nSuggested ZED_MOUNT="{new[0]:.2f} {new[1]:.2f} {new[2]:.3f} {new[3]:.3f} {new[4]:.3f} {new[5]:.2f}"'
              f"  (was {args.mount}; BASE_HEIGHT {args.base_height} unchanged)")
        print("Roll sign is from the map-frame fit; check that the left tilt shrinks on the next run.")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
