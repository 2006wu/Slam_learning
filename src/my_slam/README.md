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
- local loop-closure transform refinement
- iterative pose graph optimization

## 執行核心測試

純 C++ 核心可以在 ROS 環境之外建置。準備 C++17 編譯器、CMake、Eigen3 和 GoogleTest，從儲存庫根目錄執行：

```bash
cmake -S src/my_slam -B build/my_slam_core -DMY_SLAM_CORE_ONLY=ON
cmake --build build/my_slam_core
ctest --test-dir build/my_slam_core --output-on-failure
```

ROS 2 工作區仍使用 `colcon build --packages-select my_slam` 和 `colcon test --packages-select my_slam`。兩種建置共用核心程式和測試原始檔。

## 固定資料回放

在已安裝 MCAP 儲存外掛的 ROS 2 Jazzy 工作區建置 `my_slam`，載入 `install/setup.bash` 後，從 repo 根目錄執行 `python3 scripts/check_replay.py`。腳本以固定的靜止雷射與 TF 資料產生暫存 rosbag，檢查回放能發布位姿和佔據地圖，而且位姿漂移不超過 0.05 公尺。這個案例驗證 ROS 資料接線與靜止回歸；回環和最佳化由獨立的核心測試覆蓋。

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
4. 在 coarse candidate 周圍做局部搜尋，得到較佳的 loop-closure relative transform
5. 用 refined transform 的重疊程度做 validation
6. 將 accepted loop closure 加入 pose graph，並執行 node pose optimization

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
- local loop-closure transform refinement
- iterative pose graph optimization
- ROS 2 map / pose / TF 輸出

尚未具備：

- global relocalization
- optimized submap re-integration with stronger backend constraints / robust loss

## 下一步建議

現在比較合理的下一步是把 backend skeleton 往真正可優化的 pose graph 推進。

建議順序：

1. 為 optimizer 補 robust loss / outlier suppression
2. 讓 backend 輸出更明確的 optimization debug 指標
3. 補 relocalization / failure recovery
4. 做 bag-based tuning 與 drift / closure regression benchmark
5. 把 loop-closure refinement 從 map-overlap 搜尋提升到更穩定的 scan/submap registration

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

如果要關掉這兩個 container：

```bash
./turtle close
```

這會在 `turtlebot-develop` container 內建立一個 dashboard 型 tmux session。

dashboard window 的 pane 角色如下：

- 左邊大窗
  - 指令：`ros2 run my_slam session_log_viewer.py`
  - 目的：集中顯示重要 session log，並用不同顏色區分 `my_slam` / `bag` / `control`
- 右上
  - 指令：`ros2 run my_slam session_status_panel.py`
  - 目的：持續顯示 ROS / frontend / submap / loop closure 狀態
- 右中
  - 指令：已 source workspace 的互動 shell
  - 目的：保留一個可直接查 topic、service、node 或手動執行指令的窗格
- 右下
  - 指令：`ros2 run my_slam session_control_console.py`
  - 目的：用數字選單控制 reset、manual teleop、scripted controller 與查詢目前可用功能

真正執行中的 `ros2 launch turtlebot3_gazebo ...`、`ros2 launch my_slam ...`、`ros2 bag record ...`
會在背景的 tmux runners window 內執行。

整體資料流如下：

```text
Gazebo
  -> /scan + TF
Control console
  -> robot motion
my_slam
  -> frontend + mapping
  -> /my_slam/pose
  -> /my_slam/matched_pose
  -> /my_slam/map
  -> /my_slam/frontend_debug
session_status_panel
  -> runtime status
session_log_viewer
  -> colored important logs
```

每次用 tmux 腳本啟動時，session 會自動把 frontend debug 存到：

```text
/home/user/TurtleBot/logs/session_runs/<timestamp>/frontend_debug.csv
```

同一個 session 目錄下也會包含：

```text
logs/my_slam.log
logs/gazebo.log
logs/bag.log
logs/control_console.log
rosbag/
```

如果要手動啟動，核心等價指令如下。

```bash
ros2 launch turtlebot3_gazebo turtlebot3_world.launch.py
```

```bash
source install/setup.bash
ros2 launch my_slam my_slam_launch.py
```
