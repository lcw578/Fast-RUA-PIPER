"""Explicit task notes for physical PiPER sessions. Skill files contain no executable motion code."""

from pathlib import Path

ROOT = Path(__file__).resolve().parents[4]
TASK_SKILLS = ("stack_cups", "stack_blocks")


def load_task_skill(name):
    if name is None:
        return None
    if name not in TASK_SKILLS:
        raise ValueError(f"Unknown PiPER task skill: {name}")
    path = ROOT / "skills/piper" / f"{name}.md"
    text = path.read_text(encoding="utf-8").strip()
    if not text:
        raise ValueError(f"Empty PiPER task skill: {path}")
    return {"name": name, "path": str(path), "text": text}
