"""URDF/SRDF self-collision preflight for the PiPER arms."""
import xml.etree.ElementTree as ET
from functools import lru_cache
from pathlib import Path

import numpy as np

from .calibration import description

COLLISION_MARGIN_M = .01  # Match the FR3 IK preflight clearance margin.


class CollisionRisk(ValueError):
    def __init__(self, label, pair, clearance_m, sample):
        self.pair = pair
        self.clearance_mm = clearance_m * 1000
        self.sample = sample
        super().__init__(f"{label} on {pair}, clearance {self.clearance_mm:.1f} mm at {sample}")


def _transform(fcl, value):
    return fcl.Transform(np.asarray(value[:3, :3], float), np.asarray(value[:3, 3], float))


def _link_transforms(model, joints, width):
    frames = model.frames(joints)
    links = {"base_link": frames[0]}
    links.update({f"link{i}": frames[i] for i in range(1, 7)})
    links["gripper_base"] = frames[-1] @ model.tool.mount
    fingers = model.tool.fingers(min(float(width), model.tool.max_width_m))
    links["link7"] = frames[-1] @ fingers[0]
    links["link8"] = frames[-1] @ fingers[1]
    return links


def _objects(fcl, geometry, model, joints, width):
    return {name: fcl.CollisionObject(geometry[name], _transform(fcl, transform))
            for name, transform in _link_transforms(model, joints, width).items()}


def _triangles(path):
    raw = path.read_bytes()
    count = int.from_bytes(raw[80:84], "little")
    if count < 1 or len(raw) != 84 + 50 * count:
        raise ValueError(f"invalid collision STL {path}")
    triangles = np.ndarray((count, 3, 3), dtype="<f4", buffer=raw, offset=96,
                           strides=(50, 12, 4)).astype(float)
    if not np.isfinite(triangles).all():
        raise ValueError(f"nonfinite vertices in collision STL {path}")
    vertices, inverse = np.unique(triangles.reshape(-1, 3), axis=0, return_inverse=True)
    faces = inverse.reshape(-1, 3).astype(np.int32)
    return vertices, faces


def _collision_mesh(fcl, root, urdf_path, link):
    node = root.find(f"link[@name='{link}']/collision")
    mesh = None if node is None else node.find("geometry/mesh")
    if mesh is None:
        raise ValueError(f"missing collision mesh for {link}")
    uri = mesh.get("filename", "")
    if not uri.startswith("package://piper_description/dualmeshes/") or mesh.get("scale") is not None:
        raise ValueError(f"unexpected collision mesh for {link}")
    origin = node.find("origin")
    if origin is not None:
        xyz = np.asarray([float(v) for v in origin.get("xyz", "0 0 0").split()])
        rpy = np.asarray([float(v) for v in origin.get("rpy", "0 0 0").split()])
        if xyz.shape != (3,) or rpy.shape != (3,) or np.any(xyz) or np.any(rpy):
            raise ValueError(f"unexpected collision mesh origin for {link}")
    path = urdf_path.parent.parent / "dualmeshes" / Path(uri).name
    vertices, faces = _triangles(path)
    geometry = fcl.BVHModel()
    geometry.beginModel(len(faces), len(vertices))
    if not geometry.addSubModel(vertices, faces):
        raise ValueError(f"could not build collision mesh for {link}")
    geometry.endModel()
    return geometry


@lru_cache(maxsize=1)
def _assets():
    try:
        import fcl
    except ImportError as exc:
        raise ValueError("PiPER path preflight requires python-fcl in the active ROS Python environment") from exc
    assets = description()
    urdf_path = assets / "urdf/dual_piper.urdf"
    srdf_path = assets.parent / "piper_moveit/piper_with_gripper_moveit/config/piper.srdf"
    urdf, srdf = ET.parse(urdf_path).getroot(), ET.parse(srdf_path).getroot()
    links = ("base_link", *(f"link{i}" for i in range(1, 9)), "gripper_base")
    geometry = {name: _collision_mesh(fcl, urdf, urdf_path,
                                      "fl_" + name if name != "gripper_base" else "left_gripper_base")
                for name in links}
    disabled = {frozenset((node.get("link1"), node.get("link2")))
                for node in srdf.findall("disable_collisions")}
    pairs = tuple((a, b) for i, a in enumerate(links) for b in links[i+1:]
                  if frozenset((a, b)) not in disabled)
    request = fcl.DistanceRequest(enable_nearest_points=False)
    return fcl, geometry, pairs, request


class SelfCollision:
    def __init__(self, model):
        self.model = model
        self.fcl, self.geometry, self.pairs, self.request = _assets()

    def minimum_clearance(self, joints, width):
        objects = _objects(self.fcl, self.geometry, self.model, joints, width)
        minimum, nearest = float("inf"), None
        for first, second in self.pairs:
            distance = float(self.fcl.distance(objects[first], objects[second], self.request, self.fcl.DistanceResult()))
            clearance = distance - COLLISION_MARGIN_M
            if clearance < minimum:
                minimum, nearest = clearance, f"{first}/{second}"
        return minimum, nearest

    def check(self, joints, width, waypoint):
        clearance, pair = self.minimum_clearance(joints, width)
        if clearance <= 0.:
            raise CollisionRisk("self-collision risk", pair, clearance, waypoint)


class InterArmCollision:
    """Mesh clearance between both arms in their shared world frame."""

    def __init__(self, left_model, right_model):
        self.models = {"left": left_model, "right": right_model}
        self.fcl, self.geometry, _, self.request = _assets()
        self.links = tuple(self.geometry)
        self.left_manager = self.fcl.DynamicAABBTreeCollisionManager()
        self.right_manager = self.fcl.DynamicAABBTreeCollisionManager()
        self.objects = {
            "left": _objects(self.fcl, self.geometry, left_model, np.zeros(6), 0.),
            "right": _objects(self.fcl, self.geometry, right_model, np.zeros(6), 0.),
        }
        self.left_manager.registerObjects(list(self.objects["left"].values()))
        self.right_manager.registerObjects(list(self.objects["right"].values()))
        self.left_manager.setup()
        self.right_manager.setup()

    def minimum_clearance(self, left_joints, left_width, right_joints, right_width):
        configurations = {
            "left": (self.models["left"], left_joints, left_width),
            "right": (self.models["right"], right_joints, right_width),
        }
        for side, (model, joints, width) in configurations.items():
            transforms = _link_transforms(model, joints, width)
            for name, transform in transforms.items():
                self.objects[side][name].setTransform(_transform(self.fcl, transform))
        self.left_manager.update(list(self.objects["left"].values()))
        self.right_manager.update(list(self.objects["right"].values()))
        minimum = [float("inf"), None, None]

        def distance(first, second, request):
            result = self.fcl.DistanceResult()
            value = float(self.fcl.distance(first, second, self.request, result))
            if value < minimum[0]:
                minimum[:] = [value, first.getTranslation().copy(), second.getTranslation().copy()]
            return True, value

        self.left_manager.distance(self.right_manager, self.request, distance)
        if minimum[1] is None:
            return float("inf"), None
        left_name = next((name for name, obj in self.objects["left"].items()
                          if np.allclose(obj.getTranslation(), minimum[1])), "unknown")
        right_name = next((name for name, obj in self.objects["right"].items()
                           if np.allclose(obj.getTranslation(), minimum[2])), "unknown")
        return minimum[0] - COLLISION_MARGIN_M, f"left/{left_name} vs right/{right_name}"

    def check(self, left_joints, left_width, right_joints, right_width, waypoint):
        clearance, pair = self.minimum_clearance(left_joints, left_width, right_joints, right_width)
        if clearance <= 0.:
            raise CollisionRisk("inter-arm collision risk", pair, clearance, waypoint)
