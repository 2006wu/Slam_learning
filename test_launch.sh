#!/usr/bin/env bash

set -euo pipefail

WORKSPACE_DIR="${WORKSPACE_DIR:-/home/user/TurtleBot}"
SESSION_NAME="${SESSION_NAME:-turtlebot_ws}"
CONTROL_MODE="${1:-}"

select_control_mode() {
  local choice
  while true; do
    printf 'Select control mode [m]anual / [s]cripted: '
    IFS= read -r choice
    case "${choice}" in
      m|M|manual|Manual)
        CONTROL_MODE="manual"
        return
        ;;
      s|S|scripted|Scripted)
        CONTROL_MODE="scripted"
        return
        ;;
      *)
        echo 'Unknown choice. Use m/manual or s/scripted.'
        ;;
    esac
  done
}

if [[ -z "${CONTROL_MODE}" ]]; then
  select_control_mode
fi

case "${CONTROL_MODE}" in
  manual)
    CONTROL_COMMAND="ros2 run turtlebot_keyboard keyboard_controller"
    ;;
  scripted)
    CONTROL_COMMAND="ros2 run turtlebot_keyboard scripted_controller"
    ;;
  *)
    echo "Usage: $0 [manual|scripted]" >&2
    exit 1
    ;;
esac

if ! command -v tmux >/dev/null 2>&1; then
  echo 'tmux is not installed in the current shell.' >&2
  exit 1
fi

cd "${WORKSPACE_DIR}"

run_tmux_session() {
  local run_timestamp run_dir log_path bag_dir bag_log bag_topics
  run_timestamp="$(date +%Y%m%d_%H%M%S)"
  run_dir="${WORKSPACE_DIR}/logs/session_runs/${run_timestamp}_${CONTROL_MODE}"
  log_path="${run_dir}/frontend_debug.csv"
  bag_dir="${run_dir}/rosbag"
  bag_log="${run_dir}/bag_record.log"
  bag_topics="--topics /scan /odom /tf /tf_static /clock /my_slam/pose /my_slam/matched_pose /my_slam/map /my_slam/frontend_debug"

  mkdir -p "${run_dir}"

  if tmux has-session -t "${SESSION_NAME}" 2>/dev/null; then
    tmux attach-session -t "${SESSION_NAME}"
    return
  fi

  tmux new-session -d -s "${SESSION_NAME}" -c "${WORKSPACE_DIR}"
  tmux set-hook -t "${SESSION_NAME}" client-detached "kill-session -t ${SESSION_NAME}"
  tmux split-window -h -t "${SESSION_NAME}:0.0" -c "${WORKSPACE_DIR}"
  tmux split-window -v -t "${SESSION_NAME}:0.0" -c "${WORKSPACE_DIR}"
  tmux split-window -v -t "${SESSION_NAME}:0.1" -c "${WORKSPACE_DIR}"
  tmux split-window -v -t "${SESSION_NAME}:0.1" -c "${WORKSPACE_DIR}"
  tmux select-layout -t "${SESSION_NAME}:0" tiled

  tmux send-keys -t "${SESSION_NAME}:0.0" \
    'source /opt/ros/jazzy/setup.bash && source install/setup.bash && ros2 launch turtlebot3_gazebo turtlebot3_world.launch.py' C-m
  tmux send-keys -t "${SESSION_NAME}:0.1" \
    "source /opt/ros/jazzy/setup.bash && source install/setup.bash && ${CONTROL_COMMAND}" C-m
  tmux send-keys -t "${SESSION_NAME}:0.2" \
    'source /opt/ros/jazzy/setup.bash && source install/setup.bash && ros2 launch my_slam my_slam_launch.py' C-m
  tmux send-keys -t "${SESSION_NAME}:0.3" \
    "source /opt/ros/jazzy/setup.bash && source install/setup.bash && ros2 topic echo /my_slam/frontend_debug" C-m
  tmux send-keys -t "${SESSION_NAME}:0.4" \
    "source /opt/ros/jazzy/setup.bash && source install/setup.bash && mkdir -p '${run_dir}' && { ros2 bag record -o '${bag_dir}' ${bag_topics} > '${bag_log}' 2>&1 & } && ros2 run my_slam frontend_debug_monitor.py --ros-args -p save_csv:=true -p output_path:='${log_path}'" C-m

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
