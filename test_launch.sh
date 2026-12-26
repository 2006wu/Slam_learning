#!/usr/bin/env bash

set -euo pipefail

WORKSPACE_DIR="${WORKSPACE_DIR:-/home/user/TurtleBot}"
SESSION_NAME="${SESSION_NAME:-turtlebot_ws}"
DASHBOARD_WINDOW="${DASHBOARD_WINDOW:-dashboard}"
RUNNERS_WINDOW="${RUNNERS_WINDOW:-runners}"

if ! command -v tmux >/dev/null 2>&1; then
  echo 'tmux is not installed in the current shell.' >&2
  exit 1
fi

cd "${WORKSPACE_DIR}"

source_cmd='source /opt/ros/jazzy/setup.bash && source install/setup.bash'

run_tmux_session() {
  if tmux has-session -t "${SESSION_NAME}" 2>/dev/null; then
    tmux attach-session -t "${SESSION_NAME}"
    return
  fi

  local run_root run_timestamp run_dir control_state_path log_dir bag_dir bag_log artifact_note
  run_root="${WORKSPACE_DIR}/logs/session_runs"
  run_timestamp="$(date +%Y%m%d_%H%M%S)"
  mkdir -p "${run_root}"
  run_dir="$(mktemp -d "${run_root}/${run_timestamp}.XXXXXX")"
  log_dir="${run_dir}/logs"
  bag_dir="${run_dir}/rosbag"
  bag_log="${log_dir}/bag.log"
  control_state_path="${run_dir}/control_state.json"
  artifact_note="${run_dir}/README.txt"

  mkdir -p "${log_dir}"
  cat > "${artifact_note}" <<EOF
run_dir=${run_dir}
log_dir=${log_dir}
bag_dir=${bag_dir}
control_state_path=${control_state_path}
frontend_csv=${run_dir}/frontend_debug.csv
EOF

  tmux new-session -d -s "${SESSION_NAME}" -n "${DASHBOARD_WINDOW}" -c "${WORKSPACE_DIR}"
  tmux set-hook -t "${SESSION_NAME}" client-detached "kill-session -t ${SESSION_NAME}"
  tmux set-option -t "${SESSION_NAME}" status-style bg=colour235,fg=colour255
  tmux set-option -t "${SESSION_NAME}" pane-border-style fg=colour240
  tmux set-option -t "${SESSION_NAME}" pane-active-border-style fg=colour45

  tmux split-window -h -l 50% -t "${SESSION_NAME}:${DASHBOARD_WINDOW}.0" -c "${WORKSPACE_DIR}"
  tmux split-window -v -l 33% -t "${SESSION_NAME}:${DASHBOARD_WINDOW}.1" -c "${WORKSPACE_DIR}"

  tmux send-keys -t "${SESSION_NAME}:${DASHBOARD_WINDOW}.0" \
    "${source_cmd} && ros2 run my_slam session_log_viewer.py --source my_slam='${log_dir}/my_slam.log' --source bag='${bag_log}' --source control='${log_dir}/control_console.log'" C-m
  tmux send-keys -t "${SESSION_NAME}:${DASHBOARD_WINDOW}.1" \
    "${source_cmd} && ros2 run my_slam session_status_panel.py --control-state-path '${control_state_path}' --run-dir '${run_dir}'" C-m
  tmux send-keys -t "${SESSION_NAME}:${DASHBOARD_WINDOW}.2" \
    "${source_cmd} && ros2 run my_slam session_control_console.py --control-state-path '${control_state_path}' --run-dir '${run_dir}' --workspace-dir '${WORKSPACE_DIR}'" C-m

  tmux new-window -d -t "${SESSION_NAME}" -n "${RUNNERS_WINDOW}" -c "${WORKSPACE_DIR}"
  tmux split-window -h -t "${SESSION_NAME}:${RUNNERS_WINDOW}.0" -c "${WORKSPACE_DIR}"
  tmux split-window -v -t "${SESSION_NAME}:${RUNNERS_WINDOW}.0" -c "${WORKSPACE_DIR}"
  tmux select-layout -t "${SESSION_NAME}:${RUNNERS_WINDOW}" tiled

  tmux send-keys -t "${SESSION_NAME}:${RUNNERS_WINDOW}.0" \
    "${source_cmd} && mkdir -p '${log_dir}' && stdbuf -oL -eL ros2 launch turtlebot3_gazebo turtlebot3_world.launch.py 2>&1 | tee '${log_dir}/gazebo.log'" C-m
  tmux send-keys -t "${SESSION_NAME}:${RUNNERS_WINDOW}.1" \
    "${source_cmd} && mkdir -p '${log_dir}' && stdbuf -oL -eL ros2 launch my_slam my_slam_launch.py 2>&1 | tee '${log_dir}/my_slam.log'" C-m
  tmux send-keys -t "${SESSION_NAME}:${RUNNERS_WINDOW}.2" \
    "${source_cmd} && stdbuf -oL -eL ros2 bag record -o '${bag_dir}' --topics /scan /odom /tf /tf_static /clock /my_slam/pose /my_slam/matched_pose /my_slam/map /my_slam/frontend_debug 2>&1 | tee '${bag_log}'" C-m

  tmux select-window -t "${SESSION_NAME}:${DASHBOARD_WINDOW}"
  echo "session artifacts: ${run_dir}"
  tmux attach-session -t "${SESSION_NAME}"
}

while true; do
  run_tmux_session
  printf 'tmux detached. [Enter]=restart, c=colcon build then restart, q=quit: '
  IFS= read -r choice
  case "${choice}" in
    '')
      continue
      ;;
    c|C)
      colcon build --symlink-install
      continue
      ;;
    q|Q)
      break
      ;;
    *)
      echo 'Unknown choice. Use Enter, c, or q.'
      ;;
  esac
done
