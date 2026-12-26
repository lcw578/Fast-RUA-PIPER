#!/usr/bin/env bash
set -euo pipefail

root="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/../.." && pwd -P)"
common_git_dir="$(git -C "$root" rev-parse --path-format=absolute --git-common-dir 2>/dev/null || true)"
if [[ -z "${FAST_RUA_PIPER_DATA:-}" ]]; then
    if [[ -n "$common_git_dir" ]]; then
        repo_root="$(dirname -- "$common_git_dir")"
        FAST_RUA_PIPER_DATA="$(dirname -- "$repo_root")/fast_rua_piper_data"
    else
        FAST_RUA_PIPER_DATA="$(dirname -- "$(dirname -- "$root")")/fast_rua_piper_data"
    fi
fi
export FAST_RUA_PIPER_DATA

ros_setup="${ROS_SETUP:-/opt/ros/humble/setup.bash}"
piper_ros_setup="${PIPER_ROS_SETUP:-$HOME/piper_ros/install/setup.bash}"
if [[ ! -f "$ros_setup" || ! -f "$piper_ros_setup" ]]; then
    echo "ROS or PiPER setup file is missing" >&2
    exit 2
fi
set +u
source "$ros_setup"
source "$piper_ros_setup"
if [[ -f "$root/harness/config/piper.env.sh" ]]; then
    source "$root/harness/config/piper.env.sh"
fi
set -u

harness_python="${FAST_RUA_PIPER_HARNESS_ENV:-$FAST_RUA_PIPER_DATA/envs/fast_rua_piper_harness}/bin/python"
if [[ ! -x "$harness_python" ]]; then
    echo "Python 3.11 harness interpreter is missing at $harness_python" >&2
    exit 2
fi

export PYTHONNOUSERSITE=1 PYTHONDONTWRITEBYTECODE=1 ALLOW_MOTION=0
export QT_QPA_PLATFORM=offscreen ROS_LOCALHOST_ONLY=1 ROS_DOMAIN_ID=138 OPENBLAS_NUM_THREADS=1
export PYTHONPATH="$root/harness/src${PIPER_FCL_PATH:+:$PIPER_FCL_PATH}${PYTHONPATH:+:$PYTHONPATH}"

system_tests=(
    test_model.py test_ui.py test_kinematics.py test_capture.py test_ros.py
    test_transport.py test_commands.py test_collision.py test_driver.py test_emergency_stop.py
)
python311_tests=(
    test_adaptation_contract.py test_cli.py test_cloud_probe.py test_console.py
    test_help.py test_observation.py test_perception.py test_planning.py test_prompt.py test_stage_b.py test_task_skills.py
)

echo "Running system-Python ROS, driver, collision, and Qt tests in isolated ROS domain 138"
system_test_paths=()
for test_name in "${system_tests[@]}"; do
    system_test_paths+=("$root/harness/tests/piper/$test_name")
done
/usr/bin/python3 -m pytest -q -p no:cacheprovider "${system_test_paths[@]}"

echo "Running Python 3.11 harness and model-independent tests"
export PYTHONPATH="$root/harness/src"
export PATH="$(dirname -- "$harness_python"):$PATH"
python311_test_paths=()
for test_name in "${python311_tests[@]}"; do
    python311_test_paths+=("$root/harness/tests/piper/$test_name")
done
"$harness_python" -m pytest -q -p no:cacheprovider "${python311_test_paths[@]}"
