"""Adapt optical-frame RGB-D into the stock pinhole Camera and DepthView."""

from dataclasses import replace

import cv2
import numpy as np

from ...vision.cameras import Camera
from ...vision.rgbd import DepthView, spot
from .frames import rigid
from .model import CAMS, Lens


def check_cam(name):
    if not isinstance(name, str) or name not in CAMS:
        raise ValueError(f"expected a PiPER camera in {CAMS}")
    return name


class PiPERCameras:
    def __init__(self, meta, arrays):
        self.views = {}
        self.depth_views = {}
        for name in CAMS:
            v = meta["cameras"][name]
            rgb, depth = arrays[name]
            h, w = depth.shape
            lens = Lens(w, h, v["k"], v["d"])
            if np.any(lens.d):
                maps = cv2.initUndistortRectifyMap(lens.k, lens.d, None, lens.k, (w, h), cv2.CV_32FC1)
                rgb = cv2.remap(rgb, *maps, cv2.INTER_LINEAR)
                depth = cv2.remap(depth, *maps, cv2.INTER_NEAREST)
            color_cam = Camera.from_cv(name, lens.k, rigid(v["world_rgb"]), w, h)
            depth_cam = Camera.from_cv(name, lens.k, rigid(v["world_depth"]), w, h)
            # Robot segmentation is unavailable. Do not claim object-only depth.
            view = DepthView(name, rgb, depth, color_cam, np.zeros((h, w), bool), frame_id=meta["frame_id"])
            self.views[name] = view
            self.depth_views[name] = replace(view, camera=depth_cam)

    def to_pixel(self, xyz, cam="head"):
        from ...robot.host import point_of

        camera = self.views[check_cam(cam)].camera
        point = camera.pixel(point_of(xyz))
        return None if point is None else (round(point[0], 1), round(point[1], 1))

    def to_world(self, cam, xy, *, z=None, pair=None):
        views = self.views if pair is not None or z is not None else self.depth_views
        return spot(views, cam, xy, z=z, pair=pair, check_cam=check_cam)
