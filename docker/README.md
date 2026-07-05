# Docker Environment

這份文件只負責說明 Docker / VNC / 開發 container 的使用方式。  
專案總覽請看根目錄 [README.md](/Users/2006wu/Desktop/TurtleBot/README.md)。

## 環境內容

這個 image 提供：

- ROS 2 Jazzy
- TurtleBot3 Gazebo
- RViz
- VNC / XFCE desktop
- 開發與 build 工具

刻意不包含：

- Nav2
- Slam Toolbox
- Cartographer
- 其他第三方 SLAM / navigation stack

## 基本設定

- ROS domain ID: `77`
- RMW: `CycloneDDS`
- VNC port: `7778`
- Default VNC password: `ros`
- Default TurtleBot3 model: `burger`

## 啟動方式

### VNC desktop

在 `docker/` 目錄下：

```bash
docker compose up --build -d turtlebot-vnc
docker compose exec turtlebot-vnc bash
```

用 VNC client 連到：

```text
localhost:7778
```

常見 GUI 指令：

```bash
rviz2
ros2 launch turtlebot3_gazebo turtlebot3_world.launch.py
```

### Develop container

如果只需要 CLI 開發環境，建議從專案根目錄直接使用：

```bash
./turtle enter
```

它會：

- 確保 `turtlebot-develop` 與 `turtlebot-vnc` 已啟動
- 進入 `turtlebot-develop` container
- 自動載入 `source /opt/ros/jazzy/setup.bash`

## 與 tmux 腳本配合

建議流程：

```bash
./turtle enter
./test_launch.sh
```

這樣 Docker / container 邊界與 tmux / ROS runtime 邊界是分開的。

`./test_launch.sh` 會建立一個 dashboard：

- 左邊大窗：彩色 log viewer
- 右上：system status panel
- 右中：互動 shell
- 右下：control console

實際的 Gazebo / `my_slam` / rosbag 會在背景 tmux runners window 中執行。

如果要把兩個 container 關掉，可在專案根目錄執行：

```bash
./turtle close
```

## 常用指令

```bash
colcon build --symlink-install
source install/setup.bash
ros2 run turtlebot_keyboard keyboard_controller
ros2 run turtlebot_keyboard scripted_controller
```

錄 bag：

```bash
ros2 bag record -o bags/turtlebot3_world /scan /odom /tf /tf_static /clock
```

## 停止環境

如果是使用 `./turtle` 啟動，建議使用：

```bash
./turtle close
```

如果是直接在 `docker/` 目錄用 compose 啟動整組服務，才使用：

```bash
docker compose down
```

## 覆寫設定

```bash
TURTLEBOT3_MODEL=waffle VNC_PASSWORD=change-me \
VNC_RESOLUTION=1920x1080 docker compose up -d turtlebot-vnc
```
