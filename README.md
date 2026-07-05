# TurtleBot 2D LiDAR SLAM Project

這個專案的目標是自己實作一套可解釋、可測試的 2D LiDAR SLAM，而不是直接使用現成的 Cartographer、Slam Toolbox 或 Nav2。

目前系統定位是：

```text
2D LiDAR local SLAM frontend + occupancy grid mapper
```

也就是說，現在已經有前端定位修正與建圖，但還沒有 loop closure、pose graph 或完整全域最佳化。

## 專案分層

- `docker/`
  - Docker / VNC / 開發環境使用方式
- `docs/`
  - 目前進度、roadmap、開發流程表
- `src/my_slam/`
  - SLAM 演算法與 ROS adapter
- `src/turtlebot_keyboard/`
  - 手動與固定軌跡控制工具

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

手動控制：

```bash
./test_launch.sh manual
```

固定軌跡：

```bash
./test_launch.sh scripted
```

tmux 會開四個 pane：

- 左邊：Gazebo 世界與 TurtleBot3 模擬
- 右上：手動鍵盤控制或固定軌跡控制
- 右中：`my_slam` 節點
- 右下：`frontend_debug_monitor`，同時輸出統計與自動存 CSV

### 3. 自動記錄 debug 資料

每次用 `test_launch.sh` 啟動時，系統會自動把 frontend debug 存到：

```text
/home/user/TurtleBot/logs/frontend_debug/<timestamp>_<mode>.csv
```

這些 CSV 可用來做 matcher 參數比較與 regression analysis。

## 文件索引

- Docker 環境：[docker/README.md](/Users/2006wu/Desktop/TurtleBot/docker/README.md)
- 進度與規劃：[docs/progress.md](/Users/2006wu/Desktop/TurtleBot/docs/progress.md)
- `my_slam` 演算法說明：[src/my_slam/README.md](/Users/2006wu/Desktop/TurtleBot/src/my_slam/README.md)
- `turtlebot_keyboard` 說明：[src/turtlebot_keyboard/README.md](/Users/2006wu/Desktop/TurtleBot/src/turtlebot_keyboard/README.md)
