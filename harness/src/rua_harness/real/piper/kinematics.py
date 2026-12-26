"""Offline PiPER kinematics. SI units, column vectors, T_parent_child. No driver imports."""
from dataclasses import dataclass, replace
from pathlib import Path
import xml.etree.ElementTree as ET

import numpy as np
from scipy.optimize import least_squares
from scipy.spatial.transform import Rotation


# The deployed PiPER gripper opens to 0.1 m. The vendor URDF records the
# shorter jaw-link travel used for its mesh geometry, so the physical command
# range is an adapter fact kept here instead of changing the vendor asset.
PIPER_MAX_OPENING_M = 0.1


class IKFailure(ValueError):
    def __init__(self, message, reason, *, solver_attempts=()):
        super().__init__(message)
        self.reason = reason
        self.solver_attempts = solver_attempts


def _vector(x, n):
    a = np.asarray(x, dtype=float)
    if a.shape != (n,) or not np.isfinite(a).all():
        raise ValueError(f"expected {n} finite values")
    return a


def _rigid(value):
    t = np.array(value, dtype=float, copy=True)
    r = t[:3, :3] if t.shape == (4, 4) else None
    if (r is None or not np.isfinite(t).all() or not np.allclose(t[3], [0, 0, 0, 1], atol=1e-9, rtol=0)
            or not np.allclose(r.T @ r, np.eye(3), atol=1e-6, rtol=0) or np.linalg.det(r) < 0):
        raise ValueError("expected a rigid 4x4 pose")
    return t


def pose_error(actual, target):
    """Return translation and geodesic rotation error in mm and degrees."""
    delta = np.linalg.inv(_rigid(target)) @ _rigid(actual)
    return float(1000 * np.linalg.norm(delta[:3, 3])), float(np.degrees(Rotation.from_matrix(delta[:3, :3]).magnitude()))


def _xyz(el, name):
    return _vector(el.attrib[name].split(), 3)


def _joint(root, name, kind, parent, child):
    j = root.find(f"joint[@name='{name}']")
    if (j is None or j.get("type") != kind or j.find("parent").get("link") != parent
            or j.find("child").get("link") != child):
        raise ValueError(f"unexpected joint chain at {name}")
    t = np.eye(4)
    t[:3, 3] = _xyz(j.find("origin"), "xyz")
    t[:3, :3] = Rotation.from_euler("xyz", _xyz(j.find("origin"), "rpy")).as_matrix()
    if kind == "fixed":
        return t
    axis = _xyz(j.find("axis"), "xyz")
    limits = _vector([j.find("limit").attrib[k] for k in ("lower", "upper")], 2)
    if not np.isclose(np.linalg.norm(axis), 1) or limits[0] >= limits[1]:
        raise ValueError(f"invalid axis or limits at {name}")
    return t, axis, limits


def _mesh(root, path, link):
    """Read the unscaled binary meshes of the installed dual_piper description."""
    visual = root.find(f"link[@name='{link}']/visual")
    origin = visual.find("origin")
    mesh = visual.find("geometry/mesh")
    uri = mesh.get("filename")
    if not uri.startswith("package://piper_description/dualmeshes/") or mesh.get("scale") is not None:
        raise ValueError(f"unexpected mesh for {link}")
    if origin is not None and (np.any(_xyz(origin, "xyz")) or np.any(_xyz(origin, "rpy"))):
        raise ValueError(f"unexpected mesh origin for {link}")
    file = path.parent.parent / "dualmeshes" / Path(uri).name
    data = file.read_bytes()
    n = int.from_bytes(data[80:84], "little")
    if n < 1 or len(data) != 84 + 50 * n:
        raise ValueError(f"invalid binary STL {file}")
    tri = np.ndarray((n, 3, 3), dtype="<f4", buffer=data, offset=96, strides=(50, 12, 4)).astype(float)
    if not np.isfinite(tri).all():
        raise ValueError(f"nonfinite vertices in {file}")
    return tri


@dataclass
class Gripper:
    mount: np.ndarray
    origins: np.ndarray
    axes: np.ndarray
    max_width_m: float
    bounds: np.ndarray
    contact_span_m: tuple
    tip_m: float
    nominal_tcp: np.ndarray

    @classmethod
    def read(cls, root, path, side, prefix):
        base = side + "_gripper_base"
        mount = _joint(root, side + "_joint6_to_gripper", "fixed", prefix + "_link6", base)
        meshes = [_mesh(root, path, base)]
        origins, axes, spans, stops, tips = [], [], [], [], []
        for index, sign in [(7, 1), (8, -1)]:
            link = f"{prefix}_link{index}"
            t, axis, limit = _joint(root, f"{prefix}_joint{index}", "prismatic", base, link)
            origin = mount @ t
            direction = origin[:3, :3] @ axis * sign
            # Both pads close onto the flange XZ plane. Reject incompatible tool definitions.
            if not np.allclose(direction, [0, -sign, 0], atol=1e-5) or 0 not in limit:
                raise ValueError("unexpected jaw travel")
            stops.append(max(limit * sign))
            origins.append(origin)
            axes.append(direction)
            tri = _mesh(root, path, link)
            meshes.append(tri)
            flange = tri @ origin[:3, :3].T + origin[:3, 3]
            pad = flange[(abs(flange[:, :, 1]) < 1e-6).all(axis=1)]
            if not len(pad) or not pad[:, :, 0].min() < 0 < pad[:, :, 0].max():
                raise ValueError("no centred pad on the closing plane")
            spans.append((pad[:, :, 2].min(), pad[:, :, 2].max()))
            tips.append(flange[:, :, 2].max())
        lo, hi = max(a for a, b in spans), min(b for a, b in spans)
        if not 0 < lo < hi or min(stops) <= 0:
            raise ValueError("invalid common contact surface")
        tcp = np.eye(4)
        tcp[2, 3] = (lo + hi) / 2
        bounds = np.array([[m.min((0, 1)), m.max((0, 1))] for m in meshes])
        return cls(mount, np.array(origins), np.array(axes), 2 * min(stops), bounds, (lo, hi), max(tips), tcp)

    def fingers(self, width):
        """Flange-relative jaw transforms for a geometric pad separation."""
        if not np.isfinite(width) or not 0 <= width <= self.max_width_m:
            raise ValueError("jaw width outside URDF travel")
        t = self.origins.copy()
        t[:, :3, 3] += self.axes * (width / 2)
        return t


@dataclass
class ArmModel:
    side: str
    world_base: np.ndarray
    origins: np.ndarray
    axes: np.ndarray
    limits: np.ndarray
    tool: Gripper
    ee_tcp: np.ndarray

    @classmethod
    def from_urdf(cls, path, side, world_base, ee_tcp=None):
        if side not in ("left", "right"):
            raise ValueError("expected left or right")
        base = _rigid(world_base)
        path = Path(path)
        root = ET.parse(path).getroot()
        prefix = "fl" if side == "left" else "fr"
        # The measured base transform replaces the fixed root joint in the URDF.
        links = [prefix + "_base_link"] + [f"{prefix}_link{i}" for i in range(1, 7)]
        joints = [_joint(root, f"{prefix}_joint{i}", "revolute", links[i-1], links[i]) for i in range(1, 7)]
        tool = Gripper.read(root, path, side, prefix)
        if tool.max_width_m < PIPER_MAX_OPENING_M:
            tool = replace(tool, max_width_m=PIPER_MAX_OPENING_M)
        origin, axis, limits = map(np.array, zip(*joints))
        return cls(side, base, origin, axis, limits, tool, _rigid(tool.nominal_tcp if ee_tcp is None else ee_tcp))

    def in_limits(self, q):
        q = _vector(q, 6)
        return bool(np.all((q >= self.limits[:, 0]) & (q <= self.limits[:, 1])))

    def frames(self, q):
        """FK accepts observed encoder values even slightly beyond nominal bounds. Never clip them."""
        rotations = Rotation.from_rotvec(self.axes * _vector(q, 6)[:, None]).as_matrix()
        out = np.empty((7, 4, 4))
        out[0] = self.world_base
        for i, r in enumerate(rotations):
            out[i+1] = out[i] @ self.origins[i]
            out[i+1, :3, :3] = out[i+1, :3, :3] @ r
        return out

    def fk(self, q):
        return self.frames(q)[-1] @ self.ee_tcp

    def scene(self, q, width):
        if width is None or not np.isfinite(width) or width < 0:
            raise ValueError("invalid measured width")
        frames = self.frames(q)
        flange = frames[-1]
        return dict(frames=frames, tcp=flange @ self.ee_tcp, width=float(width),
                    model_width=min(width, self.tool.max_width_m), gripper=flange @ self.tool.mount,
                    fingers=flange @ self.tool.fingers(min(width, self.tool.max_width_m)))

    def ik(self, target, seed):
        """Bounded local 6D TCP solve. A solution is not a collision-checked trajectory."""
        goal = _rigid(target)
        lo, hi = self.limits.T
        seed = np.clip(_vector(seed, 6), lo, hi)
        radius = np.linalg.norm(self.origins[:, :3, 3], axis=1).sum() + np.linalg.norm(self.ee_tcp[:3, 3])
        if np.linalg.norm(goal[:3, 3] - self.world_base[:3, 3]) > radius + 1e-8:
            raise IKFailure("target outside reach", "ik_outside_reach")

        def residual(q):
            t = self.fk(q)
            rot = Rotation.from_matrix(goal[:3, :3].T @ t[:3, :3]).as_rotvec()
            return np.r_[t[:3, 3] - goal[:3, 3], .15 * rot]

        attempts = []
        for start in (seed, (lo + hi) * .5):
            result = least_squares(residual, start, bounds=(lo, hi), max_nfev=160,
                                   ftol=1e-12, xtol=1e-12, gtol=1e-12)
            mm, deg = pose_error(self.fk(result.x), goal)
            bounded = self.in_limits(result.x)
            if bounded and mm <= .5 and deg <= .2:
                return result.x
            attempts.append(dict(converged=bool(result.success), status=int(result.status),
                                 evaluations=int(result.nfev), in_joint_limits=bounded,
                                 error_mm=mm, error_deg=deg))
        reason = "ik_no_solution" if any(attempt["converged"] for attempt in attempts) else "ik_not_converged"
        raise IKFailure("no bounded IK solution within 0.5 mm and 0.2 deg", reason,
                        solver_attempts=attempts)
