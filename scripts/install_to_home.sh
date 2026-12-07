#!/usr/bin/env bash
set -euo pipefail

REPO_ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
STAMP="$(date +%Y%m%d_%H%M%S)"
BACKUP="$HOME/lep-inspector-backup_$STAMP"
mkdir -p "$HOME/lep_project" "$HOME/ros2_ws/src"

backup_if_exists() {
  local target="$1"
  if [ -e "$target" ]; then
    mkdir -p "$BACKUP"
    cp -a "$target" "$BACKUP/"
  fi
}

backup_if_exists "$HOME/lep_project/config"
backup_if_exists "$HOME/lep_project/scripts"
backup_if_exists "$HOME/lep_project/worlds"
backup_if_exists "$HOME/lep_project/models/lr-models"
backup_if_exists "$HOME/ros2_ws/src/camera_reader"
backup_if_exists "$HOME/ros2_ws/src/offboard_control"

cp -a "$REPO_ROOT/lep_project/." "$HOME/lep_project/"
cp -a "$REPO_ROOT/ros2_ws/src/camera_reader" "$HOME/ros2_ws/src/"
cp -a "$REPO_ROOT/ros2_ws/src/offboard_control" "$HOME/ros2_ws/src/"

printf 'Файлы проекта установлены. Резервные копии: %s\n' "${BACKUP:-не создавались}"
printf 'Дальше выполни: source /opt/ros/jazzy/setup.bash && cd ~/ros2_ws && colcon build --symlink-install\n'
