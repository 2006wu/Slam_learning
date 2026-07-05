# turtlebot_keyboard

ROS 2 Jazzy keyboard controller for TurtleBot3. It publishes
`geometry_msgs/msg/TwistStamped` commands to `/cmd_vel` at 10 Hz.

## Build and run

```bash
cd /home/user/TurtleBot
colcon build --symlink-install --packages-select turtlebot_keyboard
source install/setup.bash
ros2 run turtlebot_keyboard keyboard_controller
```

固定軌跡版本：

```bash
ros2 run turtlebot_keyboard scripted_controller
```

如果配合 workspace 根目錄的 tmux 腳本：

```bash
./turtle enter
./test_launch.sh
```

新的 tmux workflow 不再用 `test_launch.sh manual` / `scripted` 當入口。
改成在右下 `session_control_console` pane 中用數字選單選：

- `2 -> 1` 進入 manual teleop
- `2 -> 2` 啟動 scripted controller

Controls:

- `W` / `S`: move forward / backward at `0.01 m/s`
- `A` / `D`: rotate left / right at `0.01 rad/s`
- `Space` or `X`: stop
- `Ctrl-C`: stop and exit

The command continues until another movement or stop key is pressed.

## Scripted Controller

`scripted_controller` 會發布固定的 `cmd_vel` 軌跡，預設是可重現的方形路徑，適合拿來比較不同 SLAM 參數或版本。

預設參數：

- `start_delay_sec=2.0`
- `repeat=false`
- `shutdown_on_complete=true`

常用範例：

```bash
ros2 run turtlebot_keyboard scripted_controller
```

```bash
ros2 run turtlebot_keyboard scripted_controller --ros-args -p repeat:=true
```
