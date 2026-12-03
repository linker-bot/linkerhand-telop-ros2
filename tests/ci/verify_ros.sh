#!/usr/bin/env bash
set -eo pipefail

repo_dir=$(cd "$(dirname "${BASH_SOURCE[0]}")/../.." && pwd)
ros_distro=${1:?Usage: verify_ros.sh <foxy|humble|jazzy> [report-directory]}
case "$ros_distro" in
    foxy|humble|jazzy) ;;
    *) printf 'Unsupported ROS distribution: %s\n' "$ros_distro" >&2; exit 2 ;;
esac
report_dir=${2:-$(mktemp -d /tmp/teleop-ci-reports.XXXXXX)}
mkdir -p "$report_dir"
report_dir=$(cd "$report_dir" && pwd)
workspace=$(mktemp -d /tmp/teleop-ci-workspace.XXXXXX)
cp -a "$repo_dir/src" "$workspace/src"
cp "$repo_dir/VERSION.md" "$workspace/VERSION.md"
printf 'Workspace %s\nReports %s\n' "$workspace" "$report_dir"

source "/opt/ros/$ros_distro/setup.bash"
python_bin=${CI_PYTHON:-/usr/bin/python3}
export ROS_DOMAIN_ID=${TELEOP_TEST_DOMAIN_ID:-87}
if [[ "$ros_distro" == jazzy ]]; then
    export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
    unset ROS_LOCALHOST_ONLY
else
    export ROS_LOCALHOST_ONLY=1
fi
export PYTEST_DISABLE_PLUGIN_AUTOLOAD=1

cd "$workspace"
"$python_bin" "$(command -v colcon)" build --symlink-install --packages-select linkerhand_retarget \
    2>&1 | tee "$report_dir/colcon.log"
source install/setup.bash
ros2 launch linkerhand_retarget linkerhand_retarget.launch.py --show-args \
    | tee "$report_dir/launch-args.txt"

cd src/linkerhand_retarget
export PYTHONPATH="$PWD:$PWD/linkerhand_retarget${PYTHONPATH:+:$PYTHONPATH}"
# Unit tests stub ROS modules; run the live DDS tests in a separate interpreter.
unit_status=0
integration_status=0
"$python_bin" -m pytest -q tests/unit --junitxml="$report_dir/unit.xml" || unit_status=$?
"$python_bin" -m pytest -q --strict-markers \
    tests/integration/test_control_publishers.py \
    tests/integration/test_g20_ros_publish.py \
    tests/integration/test_handretarget_signal.py \
    --junitxml="$report_dir/ros.xml" || integration_status=$?
if (( unit_status != 0 || integration_status != 0 )); then
    exit 1
fi
