#!/usr/bin/env bash
# From a separate hw2 checkout, import the branch without changing main or overwriting edits.
set -eo pipefail
source_repo="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd -P)"
target="${VACUUM_WS:-$HOME/vacuum_ws}"
cd "$target"
if [[ "$(pwd -P)" != "$source_repo" ]]; then
  [[ "$(git rev-parse --show-toplevel)" == "$(pwd -P)" ]] || exit 1
  [[ -z "$(git status --porcelain)" ]] || { echo "Local changes in $target. Nothing overwritten."; exit 1; }
  git merge-base --is-ancestor ebbe2786a8fa620282b74ea0f30d05efa348b6a6 main || { echo "Unexpected HW I history."; exit 1; }
  git fetch --no-tags "$source_repo" refs/heads/hw2
  git merge-base --is-ancestor ebbe2786a8fa620282b74ea0f30d05efa348b6a6 FETCH_HEAD || exit 1
  if git show-ref --verify --quiet refs/heads/hw2; then
    git switch hw2
    git merge --ff-only FETCH_HEAD
  else
    git switch -c hw2 FETCH_HEAD
  fi
fi
[[ "$(git branch --show-current)" == hw2 ]] || { echo 'Expected branch hw2'; exit 1; }
if [[ "${1:-}" == --import-only ]]; then exit 0; fi
if [[ "${CONTAINER_ID:-}" != ubuntu-24-04 && ! -f /opt/ros/jazzy/setup.bash && ! -f /run/.containerenv ]]; then
  exec distrobox enter --name ubuntu-24-04 -- bash "$PWD/run_hw2.sh" "$@"
fi
if [[ ! -f /opt/ros/jazzy/setup.bash ]]; then
  echo 'ROS 2 Jazzy was not found in ubuntu-24-04.' >&2
  exit 1
fi
source /opt/ros/jazzy/setup.bash
missing=()
for pkg in xterm ros-jazzy-ros-gz ros-jazzy-xacro ros-jazzy-teleop-twist-keyboard \
  ros-jazzy-robot-state-publisher ros-jazzy-rviz2 ros-jazzy-tf2-tools ros-jazzy-tf2-ros-py \
  ros-jazzy-rqt-graph ros-jazzy-rqt-plot ros-jazzy-rosbag2 ros-jazzy-ament-cmake-pytest \
  python3-colcon-common-extensions python3-yaml python3-pytest; do
  if [[ "$(dpkg-query -W -f='${Status}' "$pkg" 2>/dev/null || true)" != "install ok installed" ]]; then
    missing+=("$pkg")
  fi
done
if (( ${#missing[@]} )); then
  echo "Missing Ubuntu packages: ${missing[*]}"
  sudo apt-get update
  sudo apt-get install "${missing[@]}"
  source /opt/ros/jazzy/setup.bash
fi
colcon build --build-base build/hw2 --install-base install/hw2 --packages-up-to smart_vacuum_gazebo
source install/hw2/setup.bash
colcon test --build-base build/hw2 --install-base install/hw2 --packages-select smart_vacuum_gazebo --return-code-on-test-failure
colcon test-result --test-result-base build/hw2 --verbose
if [[ "${1:-}" == --build-only ]]; then
  ros2 launch smart_vacuum_gazebo sim.launch.py --show-args
  exit 0
fi
if (( $# == 0 )); then set -- speed:=0.3 turn:=1.2; fi
if [[ " $* " != *" replay:=true "* ]]; then
  check_args=()
  if [[ " $* " == *" use_camera:=false "* ]]; then check_args+=(--no-camera); fi
  python3 tools/check_live.py "${check_args[@]}" &
  checker=$!
  trap 'if jobs -pr | grep -qx "$checker"; then kill "$checker" 2>/dev/null || true; fi' EXIT
fi
ros2 launch smart_vacuum_gazebo sim.launch.py "$@"
