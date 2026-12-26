import re
import sys
from pathlib import Path

import pytest


def test_registered_piper_task_skill_loads_from_skill_directory():
    from rua_harness.real.piper.task_skills import TASK_SKILLS, load_task_skill

    skill = load_task_skill("stack_cups")

    assert "stack_cups" in TASK_SKILLS
    assert skill["name"] == "stack_cups"
    assert Path(skill["path"]).name == "stack_cups.md"
    assert "high carry pose" in skill["text"]


def test_task_skill_is_added_to_initial_card_and_episode_records(tmp_path):
    from rua_harness.real.piper.client import ObserverClient
    from rua_harness.real.piper.session import PiPERSession

    class Recorder:
        def __init__(self):
            self.text_files = {}
            self.json_files = {}
            self.events = []

        def state(self, record):
            pass

        def write_text(self, name, text):
            self.text_files[name] = text

        def write_json(self, name, data):
            self.json_files[name] = data

        def event(self, row):
            self.events.append(row)

    with ObserverClient(demo=True) as source:
        recorder = Recorder()
        session = PiPERSession(source, "Stack the cups", sam3=False, task_skill="stack_cups")
        session.open(None, recorder, lambda *args: None)
        try:
            card, flags = session.card(None)
        finally:
            session.close()

    skill_text = Path(__file__).resolve().parents[2].joinpath("skills/piper/stack_cups.md").read_text().strip()
    assert "## Task-specific skill" in card
    assert skill_text in card
    assert flags["task_skill"] == "stack_cups"
    assert recorder.text_files["task_skill.md"] == skill_text
    assert recorder.json_files["task_skill.json"]["name"] == "stack_cups"
    assert recorder.events == [{"kind": "piper_task_skill", "name": "stack_cups"}]


def test_unknown_piper_task_skill_is_rejected():
    from rua_harness.real.piper.task_skills import load_task_skill

    with pytest.raises(ValueError, match="Unknown PiPER task skill"):
        load_task_skill("not_registered")


@pytest.mark.skipif(sys.version_info < (3, 11), reason="Harness environment only")
def test_stack_blocks_recomputes_blue_goal_and_discards_stale_targets(tmp_path):
    from rua_harness.kernel.host import Kernel
    from rua_harness.real.piper.session import PiPERSession
    from rua_harness.real.piper.task_skills import load_task_skill
    from rua_harness.robot.results import Picture, Thing

    skill = load_task_skill("stack_blocks")
    measure, home = re.findall(r"```python\n(.*?)```", skill["text"], re.S)
    compile(home, "stack_blocks.md", "exec")
    # The last run sent blue back to the former green pickup instead of the tower.
    observations = iter([
        Thing(2, "green block", True, (.585, -.249, .075), top=.10),
        Thing(2, "green block", True, (.407, -.209, .035), top=.056),
        Thing(2, "green block", False),
        Thing(2, "green block", True, (.585, -.249, .075), top=None),
        Thing(2, "green block", True, (.585, -.249, .035), top=.05),
    ])

    def dispatch(name, args, kwargs):
        if name == "measure":
            assert args == ("green block",)
            return next(observations)
        assert name == "look" and args == ("head",)
        return Picture(["head"], "synthetic")

    kernel = Kernel(tmp_path / "workspace", dispatch, proxy=PiPERSession.proxy)
    try:
        setup = "red_xy, red_top, red_width = (.585, -.249), .056, .05"
        assert not kernel.run(setup).error
        for expected in [(.585, -.249, .10), None, None, None, None]:
            stale = "bottom_goal = place_tcp = (.407, -.209, .085)"
            check = f"assert bottom_goal == {expected!r} and place_tcp is None"
            result = kernel.run(f"{stale}\n{measure}\n{check}")
            assert not result.error, result.error
    finally:
        kernel.close()
