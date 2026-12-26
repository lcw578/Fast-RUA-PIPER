"""Exact PiPER URDF/SRDF self-collision preflight tests."""

import os
from pathlib import Path

import pytest

from rua_harness.real.piper.calibration import ARCHIVE, load_models
from rua_harness.real.piper.collision import InterArmCollision, SelfCollision


def test_start_pose_is_clear_in_the_piper_urdf_mesh_model():
    data = Path(os.environ["FAST_RUA_PIPER_DATA"])
    models, _ = load_models(data / ARCHIVE)
    model = models["left"]
    checker = SelfCollision(model)

    clearance, pair = checker.minimum_clearance([.03, .5, -.6, .1, .3, .2], .1)

    assert pair and clearance > 0


def test_self_collision_preflight_rejects_nonpositive_clearance(monkeypatch):
    data = Path(os.environ["FAST_RUA_PIPER_DATA"])
    models, _ = load_models(data / ARCHIVE)
    checker = SelfCollision(models["left"])
    monkeypatch.setattr(checker, "minimum_clearance", lambda *_: (-.001, "link2/link5"))

    with pytest.raises(ValueError, match=r"self-collision risk on link2/link5.*-1.0 mm"):
        checker.check([.03, .5, -.6, .1, .3, .2], .1, "test waypoint")


def test_inter_arm_checker_rejects_overlapping_arm_meshes():
    from dataclasses import replace

    data = Path(os.environ["FAST_RUA_PIPER_DATA"])
    models, _ = load_models(data / ARCHIVE)
    left = models["left"]
    right = replace(models["right"], world_base=left.world_base.copy())
    checker = InterArmCollision(left, right)

    clearance, pair = checker.minimum_clearance(
        [.03, .5, -.6, .1, .3, .2], .1,
        [.03, .5, -.6, .1, .3, .2], .1,
    )
    checker.minimum_clearance(
        [.03, .5, -.6, .1, .3, .2], .1,
        [.03, .5, -.6, .1, .3, .2], .1,
    )

    assert pair and clearance <= 0
    assert checker.left_manager.size() == len(checker.links)
    assert checker.right_manager.size() == len(checker.links)
