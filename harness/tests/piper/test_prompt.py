"""Run the live manipulation examples through the PiPER sandbox without a robot."""
import re
import sys

import pytest

pytestmark = pytest.mark.skipif(sys.version_info < (3, 11), reason="Harness environment only")


def test_prompt_does_not_add_wait_or_depth_fallback_rules():
    from rua_harness.runtime.card import system_prompt

    prompt = system_prompt("piper")
    assert "checks that both arms' feedback advances" not in prompt
    assert "Change the view or correspondence before trying again." not in prompt
    assert "pair=(cam2, (x2, y2))" in prompt
    assert "can leave `.xyz` as None" in prompt


@pytest.mark.parametrize("arm", ["left", "right"])
@pytest.mark.parametrize("outcome", ["success", "empty", "dropped"])
def test_prompt_pauses_at_contact_and_lift_before_transfer(tmp_path, arm, outcome):
    from rua_harness.kernel.host import Kernel
    from rua_harness.real.piper.session import PiPERSession
    from rua_harness.robot.results import Grip, Move, Picture
    from rua_harness.runtime.card import system_prompt

    checking = system_prompt("piper").split("# 6. Checking and recovering")[-1]
    examples = re.findall(r"```python\n(.*?)```", checking, re.S)
    pre, grasp, place = (.3, 0, .2), (.3, 0, .05), (.4, 0, .06)
    above = (.4, 0, .2)
    calls = []

    def dispatch(name, args, kwargs):
        if name == "look":
            calls.append(("look", args[0]))
            return Picture([args[0]], "synthetic")
        side, value = args
        if name == "gripper":
            calls.append((side, value))
            held = value == "close" and outcome != "empty"
            goal = float(value == "open")
            gap = .03 if held else goal * .1
            return Grip(side, gap / .1, gap, held, goal=goal)
        assert name == "goto" and not kwargs["dry_run"]
        target = value if value is not None else tuple(x + d for x, d in zip(grasp, kwargs["by"]))
        calls.append((side, target, kwargs["grip"]))
        angles = (90, 0, 0)
        return Move(side, True, True, target, angles, target, angles,
                    dropped=outcome == "dropped" and target == above)

    kernel = Kernel(tmp_path / "workspace", dispatch, proxy=PiPERSession.proxy)
    try:
        setup = f"""
arm = {arm!r}
pregrasp_xyz, grasp_xyz, grasp_yaw = {pre}, {grasp}, 0
lift_dz, clear_z, place, view = .02, .2, {place}, 'head'
"""
        assert not kernel.run(setup).error
        phases = []
        for code in examples:
            calls.clear()
            result = kernel.run(code)
            assert not result.error, result.error
            phases.append(calls.copy())
    finally:
        kernel.close()

    assert phases[0] == [(arm, pre, "open"), (arm, grasp, None), (arm, "close"), ("look", arm + "_wrist")]
    if outcome == "empty":
        assert all(name == "look" for phase in phases[1:] for name, *_ in phase)
        return
    assert phases[1] == [(arm, (.3, 0, .07), None), ("look", "head")]
    transfer = [(arm, pre, None), (arm, above, None)]
    if outcome == "success":
        transfer += [(arm, place, None), (arm, "open"), (arm, above, None)]
    assert phases[2:] == [transfer + [("look", "head")]]
