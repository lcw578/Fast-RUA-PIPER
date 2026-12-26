"""Static-board diagnostics. Never update transforms or authorize motion."""

from itertools import combinations

import cv2
import numpy as np

from ...vision.overlay import side_by_side
from .model import CAMS

# Diagnostic for a static, known-size board only. Never change the captured depth.
BOARD_DEPTH_TOLERANCE_M = 0.040


def _distances(gaps):
    finite = gaps[np.isfinite(gaps)]
    if not len(finite):
        return dict(valid=0)
    return dict(
        valid=len(finite),
        median_mm=float(np.median(finite)),
        p95_mm=float(np.percentile(finite, 95)),
        max_mm=float(finite.max()),
    )


def inspect_board(cameras, cols, rows, square_mm):
    """Compare depth with an independent PnP board centre in each rectified view."""
    grid = np.zeros((cols * rows, 3))
    grid[:, :2] = np.mgrid[:cols, :rows].T.reshape(-1, 2)
    grid = (grid - grid.mean(axis=0)) * (square_mm / 1000)
    views, pairs, depth_points, panels = {}, {}, {}, []
    outliers = {}
    for name in CAMS:
        v = cameras.views[name]
        img = v.image.copy()
        panels.append(img)
        ok, corners = cv2.findChessboardCornersSB(
            cv2.cvtColor(img, cv2.COLOR_RGB2GRAY),
            (cols, rows),
            flags=cv2.CALIB_CB_NORMALIZE_IMAGE | cv2.CALIB_CB_ACCURACY,
        )
        views[name] = dict(detected=ok)
        caption = f"{name} | board not detected"
        if ok:
            cam = v.camera
            solved, rvec, t = cv2.solvePnP(grid, corners, cam.k, None)
            if not solved or t[2, 0] <= 0:
                raise ValueError(f"{name}: no board in front of camera")
            px = cv2.projectPoints(grid, rvec, t, cam.k, None)[0]
            rms = float(np.sqrt(np.mean(np.sum((px - corners) ** 2, axis=2))))
            # Camera stores x right, y up, -z forward. solvePnP returns optical coordinates.
            center = cam.position + cam.pose[:3, :3] @ (t.ravel() * [1, -1, -1])
            pts = [cameras.to_world(name, p).xyz for p in corners[:, 0]]
            depth_points[name] = np.array([p if p is not None else (np.nan,) * 3 for p in pts])
            # Compare a corner with its own view's PnP prediction along the depth-time
            # optical axis. This test is independent of the other camera's position.
            offsets = grid @ cv2.Rodrigues(rvec)[0].T
            expected = center + (offsets * [1, -1, -1]) @ cam.pose[:3, :3].T
            axis = -cameras.depth_views[name].camera.pose[:3, 2]
            depth_error = (depth_points[name] - expected) @ axis
            bad = outliers[name] = np.abs(depth_error) > BOARD_DEPTH_TOLERANCE_M
            valid = sum(p is not None for p in pts)
            views[name].update(
                pnp_center_m=center.tolist(), rms_px=rms, valid=valid, pixels=corners[:, 0].tolist(), points_m=pts,
                depth_outlier_indices=np.flatnonzero(bad).tolist(),
            )
            caption = f"{name} | {valid}/{len(grid)} depth | {bad.sum()} suspect | PnP {rms:.2f} px"
            for p, xyz, suspect in zip(corners[:, 0], pts, bad):
                color = (46, 255, 140) if xyz is not None else (255, 185, 0)
                if suspect:
                    color = (255, 55, 55)
                cv2.circle(img, tuple(np.rint(p).astype(int)), 2, color, -1, cv2.LINE_AA)
        cv2.rectangle(img, (0, 0), (img.shape[1], 32), (12, 29, 44), -1)
        cv2.putText(img, caption, (10, 22), cv2.FONT_HERSHEY_SIMPLEX, 0.56, (250, 250, 250), 1, cv2.LINE_AA)

    for a, b in combinations(depth_points, 2):
        delta = np.subtract(views[b]["pnp_center_m"], views[a]["pnp_center_m"]) * 1000
        # A plain checkerboard may be detected in either 180-degree ordering.
        # Report the choice and both residuals. The PnP centre is order independent.
        stats = dict(pnp_center_mm=float(np.linalg.norm(delta)), pnp_delta_mm=delta.tolist())
        candidates = []
        for reverse in (False, True):
            other = depth_points[b][::-1] if reverse else depth_points[b]
            gaps = np.linalg.norm(other - depth_points[a], axis=1) * 1000
            if np.isfinite(gaps).any():
                candidates.append((float(np.nanmedian(gaps)), reverse, gaps))
        if candidates:
            _, reverse, gaps = min(candidates, key=lambda x: x[0])
            bad = outliers[a] | (outliers[b][::-1] if reverse else outliers[b])
            stats.update(_distances(gaps))
            stats.update(
                screened=_distances(gaps[~bad]),
                reversed=reverse,
                alternative_median_mm=max(c[0] for c in candidates) if len(candidates) == 2 else None,
            )
        else:
            stats.update(valid=0, screened=dict(valid=0))
        pairs[f"{a}-{b}"] = stats

    return dict(
        inner_corners=[cols, rows], square_mm=square_mm, views=views, pairs=pairs, all_visible=len(depth_points) == 3,
        depth_tolerance_mm=BOARD_DEPTH_TOLERANCE_M * 1000,
    ), side_by_side(panels)
