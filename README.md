# TurtleBot 2D LiDAR SLAM Project

這個專案的目標是自己實作一套可解釋、可測試的 2D LiDAR SLAM，而不是直接使用現成的 Cartographer、Slam Toolbox 或 Nav2。

目前系統定位是：

```text
2D LiDAR local SLAM frontend + occupancy grid mapper
```

目前以局部定位與建圖為主，並已加入 submap、回環偵測與 pose graph 最佳化的實驗性後端。[核心架構與測試方式](src/my_slam/README.md)有完整說明。

## 專案架構

| 位置 | 內容 |
| --- | --- |
| [my_slam core](src/my_slam/src/core/) | 位姿、scan matching、occupancy grid、submap、回環候選與 pose graph 最佳化。 |
| [ROS 2 adapter](src/my_slam/src/ros/) | 接收雷射與 TF，發布位姿、地圖和除錯訊息。 |
| [核心測試](src/my_slam/test/) | 可在純 C++ 環境或 ROS 2 工作區執行的測試。 |
| [turtlebot_keyboard](src/turtlebot_keyboard/) · [maps](maps/) | 手動／固定軌跡控制及範例模擬地圖。 |
| [Docker](docker/README.md) · [進度](docs/progress.md) | 開發環境、目前完成範圍與後續驗證。 |

## 系統架構

```text
/scan + TF(odom <- laser)
  -> LaserScanConverter
  -> Frontend::process(scan, odom_from_laser)
       -> odometry prediction
       -> correlative scan matching
       -> pose selection
       -> SlamSystem::addScanAtPose(scan, selected_pose)
            -> ScanInserter
            -> RayCaster
            -> OccupancyGrid
  -> /my_slam/pose
  -> /my_slam/matched_pose
  -> TF(map -> odom)
  -> /my_slam/map
  -> /my_slam/frontend_debug
```

模組邊界是：

- ROS / Gazebo 提供 `/scan`、TF、模擬環境
- `my_slam` 負責 localization frontend 與 mapping
- `turtlebot_keyboard` 負責手動或固定軌跡控制

## 如何使用

### 1. 進入開發 container

```bash
./turtle enter
```

這會：

- 確保 `turtlebot-develop` 與 `turtlebot-vnc` 已啟動
- 進入 `turtlebot-develop` container
- 在進去後先自動 `source /opt/ros/jazzy/setup.bash`

如果要把兩個 container 關掉：

```bash
./turtle close
```

### 2. 啟動 tmux 驗證環境

```bash
./test_launch.sh
```

tmux 目前會開一個 dashboard window：

- 左邊大窗：彩色 log viewer，只顯示重要 session log
- 右上：system status panel，顯示 ROS / frontend / submap / loop closure 狀態
- 右下：control console，用數字選單控制 reset、manual teleop、scripted controller 與查詢功能

實際的 Gazebo / `my_slam` / rosbag 會在背景的 tmux runners window 裡執行，主畫面只保留觀察與控制。

### 3. 自動記錄 debug 資料

每次用 `test_launch.sh` 啟動時，系統會自動把 frontend debug 存到：

```text
/home/user/TurtleBot/logs/session_runs/<timestamp>/frontend_debug.csv
```

同一個 session 目錄下也會包含：

- `logs/my_slam.log`
- `logs/gazebo.log`
- `logs/bag.log`
- `logs/control_console.log`
- `rosbag/`

這些資料可用來做 matcher 參數比較、session 回放與 regression analysis。

## 文件索引

- Docker 環境：[docker/README.md](docker/README.md)
- 進度與規劃：[docs/progress.md](docs/progress.md)
- `my_slam` 演算法說明：[src/my_slam/README.md](src/my_slam/README.md)
- `turtlebot_keyboard` 說明：[src/turtlebot_keyboard/README.md](src/turtlebot_keyboard/README.md)
