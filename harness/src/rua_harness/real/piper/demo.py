"""Synthetic calibrated rig. No ROS imports or real calibration files."""

import time

import cv2
import numpy as np

from .model import CAMS, SIDES, Buffer, Lens, settings


def look_at(eye):
    z = -np.array(eye) / np.linalg.norm(eye)
    x = np.cross(z, [0.0, 0.0, 1.0])
    x /= np.linalg.norm(x)
    t = np.eye(4)
    t[:3, :] = np.column_stack([x, np.cross(z, x), z, eye])
    return t


def tabletop(t, lens):
    """Intersect rays with a grid and the tops of three calibration targets."""
    w, h = lens.size
    u, v = np.meshgrid(np.arange(w), np.arange(h))
    ray = np.stack((u, v, np.ones_like(u)), axis=-1) @ np.linalg.inv(lens.k).T @ t[:3, :3].T
    eye = t[:3, 3]
    depth = -eye[2] / ray[:, :, 2]
    x, y, _ = (eye + depth[..., None] * ray).transpose(2, 0, 1)
    rgb = np.empty((h, w, 3), np.uint8)
    rgb[:] = [190, 201, 204]
    rgb[(abs(x) > 0.49) | (abs(y) > 0.32)] = [62, 78, 91]
    grid = (np.abs(x - np.round(x, 1)) < 0.0009) | (np.abs(y - np.round(y, 1)) < 0.0009)
    rgb[grid] = (rgb[grid] * 0.78).astype(np.uint8)
    for cx, cy, top, color in [
        (-0.089, 0.08, 0.048, [222, 89, 66]),
        (0.09, 0.046, 0.07, [33, 129, 170]),
        (0.015, -0.072, 0.035, [237, 170, 53]),
    ]:
        for z in np.linspace(0.001, top, 40):
            d = (z - eye[2]) / ray[:, :, 2]
            dx = eye[0] + ray[:, :, 0] * d - cx
            dy = eye[1] + ray[:, :, 1] * d - cy
            hit = (abs(dx) < 0.031) & (abs(dy) < 0.031) & (d < depth)
            rgb[hit] = color if z == top else np.multiply(color, 0.7)
            depth[hit] = d[hit]
    for x0 in [-0.15, 0.15]:
        for y0 in [-0.11, 0.11]:
            center = lens.pixel([x0, y0, 0], t)
            if center:
                center = tuple(np.rint(center).astype(int))
                cv2.circle(rgb, center, 8, (245, 248, 250), -1, cv2.LINE_AA)
                cv2.circle(rgb, center, 5, (36, 51, 68), -1, cv2.LINE_AA)
    return rgb, depth.astype(np.float32)


class Demo:
    def __init__(self):
        self.cfg = settings()
        self.cfg["table_z_m"] = 0.0
        self.cfg["head"]["world_camera"] = look_at([0.0, -0.43, 0.72])
        self.buffer = Buffer(self.cfg)
        self.lens = Lens(640, 400, [[570, 0, 320], [0, 570, 200], [0, 0, 1]], [])
        self.images = {"head": tabletop(self.cfg["head"]["world_camera"], self.lens)}
        self.poses = {}
        for side, sign in zip(SIDES, [-1, 1]):
            base, ee, tcp = np.eye(4), np.eye(4), np.eye(4)
            base[0, 3] = sign * 0.32
            ee[:3, 3] = [-sign * 0.21, -0.045, 0.235]
            tcp[2, 3] = -0.095
            self.poses[side] = ee
            camera = look_at([sign * 0.145, -0.22, 0.45])
            self.cfg[side].update(world_base=base, ee_camera=np.linalg.inv(base @ ee) @ camera, ee_tcp=tcp)
            self.images[side + "_wrist"] = tabletop(camera, self.lens)

    def snapshot(self):
        now = time.time()
        for i, cam in enumerate(CAMS):
            rgb, depth = self.images[cam]
            stamp = now - 0.012 - i * 0.002
            for kind, value in (("rgb", rgb), ("depth", depth), ("info", self.lens)):
                self.buffer.put(cam, kind, stamp, value, cam)
        for i, side in enumerate(SIDES):
            width = 0.034 + 0.012 * np.sin(now + i * 2)
            self.buffer.put(side, "pose", now - 0.014, self.poses[side])
            self.buffer.put(side, "joint", now - 0.014, (np.zeros(6), width))
        return self.buffer.snapshot(now)
