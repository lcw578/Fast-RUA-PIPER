"""PiPER feedback and Python help for the dual-arm interface."""

from dataclasses import dataclass

from ...robot.proxy import Robot as DualRobot
from ...robot.results import ArmStatus


@dataclass(repr=False)
class ObservedArm(ArmStatus):
    """Arm feedback with a measured gap and potentially unknown target or home pose."""

    width_m: float = 0.0
    in_limits: bool | None = None

    def __repr__(self):
        notice = " [outside model limits]" if self.in_limits is False else ""
        home = ("unknown" if self.home_dist_m is None else
                f"{self.home_dist_m * 1000:.1f} mm / {self.home_turn_deg:.2f} deg")
        grip = "" if self.gripper is None else f"opening {self.gripper:.3f}, "
        holding = "unknown" if self.holding is None else ("inferred" if self.holding else "no")
        return (
            f"{self.arm}: {self.point} {tuple(round(x, 5) for x in self.at)} "
            f"pitch/yaw/roll {self.angles} deg, width {self.width_m:.4f} m, "
            f"{grip}holding {holding}, home {home}, goal {self.goal if self.goal is not None else 'unknown'}{notice}"
        )

    __str__ = __repr__


class Robot(DualRobot):
    """PiPER dual-arm API. X forward, Y left, Z up."""

    def __init__(self, call):
        # The stock worker-to-host wire accepts stock results and plain points.
        # This includes arm references nested inside look(marks=...).
        def points(value):
            if isinstance(value, ObservedArm):
                return value.at
            if type(value) in (tuple, list):
                return type(value)(points(x) for x in value)
            if type(value) is dict:
                return {k: points(v) for k, v in value.items()}
            return value

        super().__init__(lambda name, args, kwargs: call(name, points(args), points(kwargs)))

    def goto(self, arm, xyz=None, *, by=None, pitch=None, yaw=None, roll=None, grip=None,
             path="joint", dry_run=False, contact=False, gentle=False):
        """Move the left or right grasp point (TCP), or preview the target with dry_run=True.

        Use arm='left' or 'right'. Give xyz in metres from the left base (x forward, y left,
        z up). by=(dx, dy, dz) adds a world offset to xyz, or to the measured TCP if xyz is omitted.
        Angles are degrees. Pitch 0 points level, 90 straight down. Yaw 0 points forward,
        90 left. Roll turns the fingers about the approach direction. At pitch 90 and roll 0,
        yaw 0 closes along y and yaw 90 along x. Omitted angles retain the last commanded
        orientation, initially the session start. Previews do not change it.

        grip='open'/1 or 'close'/0 starts at departure. Omit grip to retain the gripper target.
        With no previous target the first move can use the measured gap. To release on arrival,
        check the move first, then call robot.gripper(). goto uses path='joint' to solve one
        IK goal and send one Move J after joint-sweep preflight. With contact=True or any other
        path, a preview returns .ok=False and live motion is refused.
        The driver sets speed. Setting gentle=True does not slow the arm.

        dry_run=True checks the endpoint and sampled path from current feedback without moving
        or spending steps. Checks include IK, joint limits, workspace, table height, self-collision
        and the other arm's swept clearance. The TCP can curve during Move J. Allow room for
        held objects and nearby obstacles, which are not in the robot mesh model.
        Execution rechecks positions before sending the target. The original 0.01 rad/s
        threshold is a reference only because PiPER's reported velocity can jump at rest.
        Returns a Move. Check .ok and .notes before continuing. Inspect .at, .angles, .moved
        and .dropped, plus .steps and .steps_left. A failed preview can return .ok=False.
        Preflight refusal reasons appear in .notes for previews and in NotExecuted for live
        calls. The summary distinguishes IK, endpoint error, joint limits, workspace, table
        height, self-collision and inter-arm clearance. On a hardware fault or unconfirmed
        execution, stop and check feedback.
        """
        return super().goto(arm, xyz, by=by, pitch=pitch, yaw=yaw, roll=roll, grip=grip,
                            path=path, dry_run=dry_run, contact=contact, gentle=gentle)

    def arc(self, arm, center, angle, *, axis="z", grip=None, dry_run=False):
        """Swing the left or right TCP and hand together around a world axis through center.

        Use arm='left' or 'right'. Give center in world metres. axis is 'x', 'y', 'z',
        a signed axis such as '-z', or a nonzero direction vector. Give a nonzero angle
        of at most 180 degrees in either direction. Positive is counter-clockwise seen
        from the axis's tip. About 'z', a point ahead of center swings to the left.
        grip='open'/1 or 'close'/0 starts at departure. Omit it to retain the grip.

        Start with the arm still. dry_run=True checks workspace, table height and IK
        along the sampled arc without motion or spending steps. Execution uses joint
        waypoints and waits for each one. The path between them is approximate.
        Self-collision and clearance to the other arm are checked. Returns a Move. Check .ok, .at, .angles, .steps,
        .steps_left, .dropped and .notes. A drop cancels the remaining waypoints.
        A refusal before motion raises NotExecuted. Stop on a partial execution fault.
        """
        return self._call("arc", (arm, center, angle), dict(axis=axis, grip=grip, dry_run=dry_run))

    def gripper(self, arm, opening):
        """Open or close the left or right gripper. The maximum jaw gap is 0.1 m (10 cm).

        In live control, use 'open' or 1 for fully open and 'close' or 0 for fully closed.
        The arm must be still. The command keeps its six joint targets. Returns a Grip
        with .goal (requested opening), .width_m (measured gap in metres), .opening
        (normalized feedback), .holding, .steps and .steps_left. Closing travel and a
        stable gap suggest contact. Verify the object in a fresh view.
        """
        return super().gripper(arm, opening)

    def home(self, arm="both"):
        """Return to the session's initial joint positions while retaining the gripper target.

        In live control, choose 'left', 'right' or 'both' (left then right). Clear the route
        first. The host samples each return path before sending one Move J per arm.
        There is no automatic lift. The grasp point can curve during the return.
        Each arm must be still before its turn.
        Returns a Homing with .ok, .dropped, .notes, .steps and .steps_left. Its .arms
        maps each arm to (position error in mm, orientation error in degrees).
        """
        return super().home(arm)

    def wait(self, n):
        """Wait 1 to 400 steps of 1/15 s each and return a feedback snapshot.

        Use an integer n within the remaining budget. Returns a Waited with .steps,
        .steps_left, .step_s and the feedback captured after the wait. This sends no motion command.
        Call robot.look() after waiting to see what changed.
        """
        return super().wait(n)

    def find(self, cam="head", text=None, *, at=None, points=None, labels=None, box=None):
        """Find SAM3 outlines in one camera's current picture, highest score first.

        Choose 'head', 'left_wrist' or 'right_wrist'. Give a short phrase ('red cup') or
        prompt with at=(x, y), points=[(x, y), ...] with labels (1 on, 0 off the object),
        or box=(x0, y0, x1, y1). Use full-image pixels. Returns a MaskList, possibly empty.
        Check the chosen outline with robot.look(cam, masks=...) before the next frame refresh.
        """
        return super().find(cam, text, at=at, points=points, labels=labels, box=box)

    def measure(self, target, *, cams="auto"):
        """Measure a Thing from visible RGB-D surfaces with SAM3. Check .found first.

        Give text, a current Mask, (cam, (x, y)), masks of one object from different cameras,
        or a previously measured Thing to locate again. 'auto' considers all three cameras.
        A camera list must include the views of any supplied masks or pixel.
        If text matches several objects in a view, use robot.find() and select a Mask or pixel.
        Read .why_missing on failure. On success inspect .center, .top, .size, .grip_yaw,
        .on_z, .views and .warning. Positions and sizes are in metres, yaw in degrees.
        """
        return super().measure(target, cams=cams)

    def to_world(self, cam, xy, *, z=None, pair=None):
        """Recover a world point in metres from pixel (x, y) using aligned depth by default.

        Give z to intersect the pixel ray with a known world height, or pair=(cam2, (x2, y2))
        to triangulate the same point in two views. Returns a Spot (.xyz, .source, .warning).
        Invalid depth, an invalid plane intersection or a poor ray pair can give .xyz=None.
        """
        return super().to_world(cam, xy, z=z, pair=pair)

    def to_pixel(self, xyz, cam="head"):
        """Project a world point in metres to pixel (x, y) in the current view, or None if outside.

        The projection uses the RGB camera pose and does not check occlusion.
        """
        return super().to_pixel(xyz, cam)

    @property
    def task(self):
        """TaskInfo with .instruction, .start[arm] (TCP metres and degrees), .step, .step_limit and .steps_left."""
        return super().task

    def state(self):
        """Read both arms as a Status. Select .left, .right or [arm].

        Robot sessions report .step, .step_limit and .steps_left across both arms.
        Each arm gives .at (world TCP in metres), .angles (pitch, yaw, roll in degrees),
        .joints (radians), .width_m (measured gap), .gripper (normalized opening),
        .goal (target opening), .holding (inferred), .home_dist_m, .home_turn_deg and .in_limits.
        Unknown fields can be None. Robot sessions read live feedback. Observation and
        replay sessions use the captured frame.
        """
        return super().state()

    def image(self, cam="head"):
        """The current RGB picture of a camera as a numpy array (H, W, 3), uint8.

        Choose 'head', 'left_wrist' or 'right_wrist'. Index the copy as image[y, x].
        """
        return super().image(cam)

    def depth(self, cam="head"):
        """Aligned optical-axis depth in metres as a float32 array (H, W).

        Choose 'head', 'left_wrist' or 'right_wrist'. Index the copy as depth[y, x].
        Use robot.to_world(cam, (x, y)) for the corresponding world point.
        """
        return self._call("depth", (cam,), {})

    def look(self, cams="head", *, grid=False, marks=None, masks=None, crop=None, zoom=None,
             tile=False, note=None):
        """Attach camera views to this cell and return a Picture. A plain look refreshes all three.

        Choose 'head', 'left_wrist', 'right_wrist', a list or 'all'. tile=True combines views.
        Use grid=True for pixel labels, marks for (x, y), (x, y, label) or ('world', xyz, label),
        and note for a caption. crop=(x0, y0, x1, y1) requires one camera. zoom enlarges the
        view while labels retain full-image coordinates.
        With masks, draw Masks or Things on their cached frame, even after a move. A refresh
        expires the masks. To see a new result, call robot.look() without masks.
        """
        return super().look(cams, grid=grid, marks=marks, masks=masks, crop=crop, zoom=zoom,
                            tile=tile, note=note)

    def camera(self, cam="head"):
        """Read CameraInfo for the RGB frame in 'head', 'left_wrist' or 'right_wrist'.

        Use .width, .height, .focal_px, .fy_px, .center_px and .k for the image geometry.
        .position is in world metres and .rotation maps camera axes into the world frame.
        The camera looks along its negative z axis with positive y up in the image.
        """
        return super().camera(cam)

    @property
    def things(self):
        """List of this session's latest Thing records. Use robot.measure(thing) to locate one again."""
        return super().things

    def __repr__(self):
        return "PiPER: state, goto, arc, gripper, home, wait, task, image, depth, look, camera, find, measure, to_world, to_pixel, things"
