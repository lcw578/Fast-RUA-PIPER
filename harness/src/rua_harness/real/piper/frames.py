"""Left base world (+X forward, +Y left, +Z up). Column vectors, metres."""

import numpy as np

from ...benches.pose import angles_of

# Columns in native TCP coordinates: approach, finger line, their cross product.
NATIVE_FROM_TOOL = np.array([[0.0, 0.0, -1.0], [0.0, 1.0, 0.0], [1.0, 0.0, 0.0]])


def rigid(value):
    t = np.asarray(value, float)
    if (
        t.shape != (4, 4)
        or not np.isfinite(t).all()
        or not np.allclose(t[3], [0, 0, 0, 1])
        or not np.allclose(t[:3, :3].T @ t[:3, :3], np.eye(3), atol=1e-5)
        or np.linalg.det(t[:3, :3]) < 0
    ):
        raise ValueError("invalid observation transform")
    return t


def tool_angles(world_tcp):
    return angles_of(rigid(world_tcp)[:3, :3] @ NATIVE_FROM_TOOL)
