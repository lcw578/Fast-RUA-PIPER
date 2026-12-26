import json
import os
import subprocess
from pathlib import Path


ROOT = Path(__file__).resolve().parents[2]
EVAL = ROOT.parent / "examples" / "eval" / "eval_piper.sh"


def test_piper_prompt_contract_files_exist():
    prompts = ROOT / "prompts" / "piper"
    assert (prompts / "01-world.robolab.md").is_file()
    assert (prompts / "02-seeing.robolab.md").is_file()


def test_piper_config_declares_adaptation_fields():
    config = json.loads((ROOT / "config" / "piper.example.json").read_text())
    assert {"robot", "hardware", "workspace"}.issubset(config)
    assert {"grippers", "cameras"}.issubset(config["hardware"])
    assert {"table_z_m", "xyz_m", "max_bringup_speed_m_s"}.issubset(config["workspace"])


def test_eval_script_is_read_only_by_default():
    text = EVAL.read_text()
    assert "ALLOW_MOTION" in text
    assert "--check" in text


def test_eval_default_data_is_relative_to_the_main_git_repository(tmp_path):
    capture = tmp_path / "data.txt"
    fake_python = tmp_path / "python"
    fake_python.write_text("#!/usr/bin/env bash\nprintf '%s\n' \"$FAST_RUA_PIPER_DATA\" > \"$CAPTURE\"\n")
    fake_python.chmod(0o755)
    env = os.environ.copy()
    env.pop("FAST_RUA_PIPER_DATA", None)
    env["RUA_HARNESS_PYTHON"] = str(fake_python)
    env["CAPTURE"] = str(capture)

    result = subprocess.run([str(EVAL), "--check", "--demo"], env=env, capture_output=True, text=True, timeout=10)

    assert result.returncode == 0, result.stderr
    common_dir = Path(subprocess.check_output(
        ["git", "rev-parse", "--path-format=absolute", "--git-common-dir"], cwd=ROOT.parent.parent, text=True
    ).strip())
    expected = common_dir.parent.parent / "fast_rua_piper_data"
    assert Path(capture.read_text().strip()) == expected
