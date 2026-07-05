# my_slam core

`my_slam` 目前是一個 2D LiDAR local SLAM frontend，已經開始往 submap + backend 架構重構。核心流程是：

1. 用 odometry/TF 預測相鄰 scan 之間的位姿變化
2. 用 active submap 上的局部 scan-to-map correlative matching 修正 pose
3. 用修正後的 pose 更新 active submap
4. 把 frozen submaps 與 pose graph node pose 組成 global map

它目前還不是完整 SLAM backend，但已經有：

- active / frozen submap 分層
- pose graph skeleton
- weighted pose graph edges
- global map builder
- loop closure candidate search
- loop closure candidate validation
- iterative pose graph optimization

## 架構總覽

```text
/scan + TF(odom <- laser)
  -> LaserScanConverter
  -> Frontend::process(scan, odom_from_laser)
       -> odometry prediction
       -> correlative scan matching against active submap
       -> pose selection
       -> ActiveSubmap::addScan(scan, selected_pose)
       -> SubmapCollection
            -> ActiveSubmap
            -> FrozenSubmaps
            -> PoseGraph
            -> LoopClosureDetector
            -> LoopClosureValidator
            -> PoseGraphOptimizer
       -> GlobalMapBuilder
  -> /my_slam/pose
  -> /my_slam/matched_pose
  -> TF(map -> odom)
  -> /my_slam/map
```

## 資料流

### 1. 輸入

- `/scan` 提供 ranges
- `TF(odom <- laser)` 提供目前雷射位姿
- `LaserScanConverter` 把 ROS 訊息轉成核心用的 `LaserScan`
- TF 轉成 `SE2 odom_from_laser`

### 2. 前端

`Frontend::process()` 做三件事：

1. 用前後兩次 odometry 的相對運動產生 `predicted_pose`
2. active submap bootstrap 後執行 `CorrelativeMatcher::match()`
3. 在 `predicted_pose` 和 `match.pose` 之間選出 `selected_pose`

原則是：

- odometry 負責短期連續運動
- scan matching 負責局部漂移修正
- matcher rejected 時回退到 prediction
- matcher 現在只依賴 active submap，不再依賴全域累積 map

### 3. Submap 流程

目前的 frontend/backend 資料流是：

```text
Frontend
  -> ActiveSubmap
  -> FrozenSubmaps
  -> PoseGraph
  -> GlobalMapBuilder
```

active submap 會持續累積 scan。當 keyframe 數量達到門檻後：

1. 目前 active submap 轉成 frozen submap
2. PoseGraph 建立新的 node 與 sequential edge
3. 對新的 active submap 執行 loop closure candidate search
4. 用 active submap 與 frozen submap 的重疊程度做 validation
5. 將 accepted loop closure 加入 pose graph，並執行 node pose optimization

### 4. 地圖更新

`SlamSystem::addScanAtPose()` 先檢查：

- timestamp 必須有限
- timestamp 不可倒退
- beam endpoint 必須有限

之後交給 `ScanInserter`：

- 把 beam endpoint 轉到 world frame
- 用 `RayCaster` 找出 ray 穿過的格子
- 中間格子更新為 free
- hit endpoint 更新為 occupied
- 同一筆 scan 內 occupied 優先於 free

## 演算法層級

### Layer 0: 幾何與感測資料

- `math/se2.*`
- `sensor/laser_scan.*`

### Layer 1: 地圖資料結構

- `mapping/occupancy_grid.*`

### Layer 2: 單筆 scan 寫圖

- `mapping/ray_caster.*`
- `mapping/scan_inserter.*`
- `slam_system.*`

### Layer 3: 前端定位與修正

- `matching/correlative_matcher.*`
- `frontend/frontend.*`

### Layer 4: Submap / Backend Skeleton

- `frontend/submap_collection.*`
- `frontend/loop_closure_detector.*`
- `frontend/pose_graph_optimizer.*`
- `frontend/global_map_builder.*`

### Layer 5: ROS 整合與輸出

- `src/ros/slam_node.cpp`

## 目前定位

```text
2D LiDAR local SLAM frontend + occupancy grid mapper
```

已具備：

- odometry-predicted local frontend
- active-submap scan-to-map correction
- active/frozen submap split
- pose graph node + weighted sequential / loop-closure edges
- pose-graph-aware global map composition
- loop closure candidate search
- loop closure candidate validation
- iterative pose graph optimization
- ROS 2 map / pose / TF 輸出

尚未具備：

- global relocalization
- richer loop-closure relative-pose estimation beyond the current candidate geometry
- optimized submap re-integration with stronger backend constraints / robust loss

## 下一步建議

現在比較合理的下一步是把 backend skeleton 往真正可優化的 pose graph 推進。

建議順序：

1. 強化 loop closure relative transform estimation，不只用目前 candidate 幾何
2. 為 optimizer 補 robust loss / outlier suppression
3. 讓 backend 輸出更明確的 optimization debug 指標
4. 補 relocalization / failure recovery
5. 做 bag-based tuning 與 drift / closure regression benchmark

## 建置與測試

```bash
cd /home/user/TurtleBot
colcon build --packages-select my_slam --symlink-install
colcon test --packages-select my_slam --event-handlers console_direct+
colcon test-result --verbose
```

## TurtleBot3 驗證

建議直接使用 workspace 根目錄的 tmux 腳本：

```bash
cd /Users/2006wu/Desktop/TurtleBot
./turtle enter
./test_launch.sh
```

`./turtle enter` 會先確保 develop / VNC container 已啟動，並在進入 `turtlebot-develop`
後自動載入 `/opt/ros/jazzy/setup.bash`。

固定軌跡模式：

```bash
./turtle enter
./test_launch.sh scripted
```

手動鍵盤模式：

```bash
./turtle enter
./test_launch.sh manual
```

如果要關掉這兩個 container：

```bash
./turtle close
```

這會在 `turtlebot-develop` container 內建立一個四窗 tmux session。

四個 pane 的用途如下：

- 左邊大窗
  - 指令：`ros2 launch turtlebot3_gazebo turtlebot3_world.launch.py`
  - 目的：啟動 Gazebo、機器人、LiDAR、TF 與模擬時間，作為 SLAM 的資料來源
- 右上
  - 指令：`ros2 run turtlebot_keyboard keyboard_controller` 或 `ros2 run turtlebot_keyboard scripted_controller`
  - 目的：手動控制或固定軌跡控制 TurtleBot 移動，產生可比較的 scan 與 odometry 變化
- 右中
  - 指令：`ros2 launch my_slam my_slam_launch.py`
  - 目的：執行 frontend prediction、scan matching、map update，並發布 pose / map / debug topic
- 右下
  - 指令：`ros2 run my_slam frontend_debug_monitor.py`
  - 目的：訂閱 `/my_slam/frontend_debug`，持續輸出 matcher 的統計結果，並自動寫入 CSV

整體資料流如下：

```text
Gazebo
  -> /scan + TF
Keyboard controller
  -> robot motion
my_slam
  -> frontend + mapping
  -> /my_slam/pose
  -> /my_slam/matched_pose
  -> /my_slam/map
  -> /my_slam/frontend_debug
frontend_debug_monitor
  -> runtime statistics
  -> CSV logging
```

每次用 tmux 腳本啟動時，右下 pane 會自動把 frontend debug 存到：

```text
/home/user/TurtleBot/logs/frontend_debug/<timestamp>_<mode>.csv
```

如果要手動啟動，各窗等價指令如下。

```bash
ros2 launch turtlebot3_gazebo turtlebot3_world.launch.py
```

```bash
source install/setup.bash
ros2 launch my_slam my_slam_launch.py
```
