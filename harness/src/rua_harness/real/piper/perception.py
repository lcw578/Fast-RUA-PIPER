"""SAM3 segmentation with the shared Fast-RUA RGB-D scene implementation."""

import numpy as np

from ...vision.matching import MIN_PIXELS
from ...vision.rgbd import MAX_PICTURE_SHARE, DepthScene
from ...vision.sam3_client import Sam3Client
from .cameras import check_cam
from .model import CAMS, SIDES

SAM = "http://127.0.0.1:18300"


def surface(view, mask):
    """Median of visible surface points. Conservative diagnostics for small tabletop targets."""
    n = int(mask.sum())
    result = dict(surface_m=None, mask_px=n)
    if not MIN_PIXELS <= n <= MAX_PICTURE_SHARE * mask.size:
        return dict(result, reason="mask size")
    if mask[[0, -1]].any() or mask[:, [0, -1]].any():
        return dict(result, reason="cropped at image edge")
    points = view.points(mask)
    result["support"] = len(points)
    if len(points) < max(MIN_PIXELS, 0.3 * n):
        return dict(result, reason="insufficient depth")
    axis = -view.camera.pose[:3, 2]
    spread = np.ptp(np.percentile(points @ axis, [10, 90]))
    result["depth_span_m"] = float(spread)
    if spread > 0.12:
        return dict(result, reason="wide depth distribution")
    return dict(result, surface_m=np.median(points, axis=0).tolist())


class PiPERScene(DepthScene):
    """Bind the shared RGB-D fitter to PiPER's three cameras and two arms."""

    def __init__(self, host):
        client = Sam3Client(SAM)
        try:
            super().__init__(SAM, cams=list(CAMS), check_cam=check_cam, client=client)
        except Exception:
            client.close()
            raise
        self.bind(lambda names: {c: host.cameras.depth_views[check_cam(c)] for c in names},
                  hands={s: lambda s=s: host.feedback["arms"][s]["tcp"] for s in SIDES} if host.robot else {})
