# Progress And Roadmap

這份文件記錄目前進度、開發邊界與後續規劃。  
專案總覽與使用方式請看根目錄 [README.md](/Users/2006wu/Desktop/TurtleBot/README.md)。

## Milestones

| Milestone | Goal | Status | Done | Next Action |
|---|---|---|---|---|
| M0 | 固定輸入、座標系與評估方式 | In Progress | 建立 tmux workflow、manual/scripted controller、frontend debug CSV logging | 錄製固定 bag，建立 replay workflow |
| M1 | 純 odometry mapping | Completed | log-odds grid、ray tracing、scan insertion、pure mapping pipeline | 以固定 bag 做穩定性確認 |
| M2 | 局部 scan matching frontend | Completed | correlative matcher、odometry prediction、matcher fallback、`map -> odom`、debug topic | 用固定資料調 matcher 參數 |
| M3 | Continuous matcher | Not Started | 尚未加入 distance field、Jacobian、Gauss-Newton | 實作 continuous refinement 與 Jacobian tests |
| M4 | Keyframe / Submap | Not Started | 尚未導入 active / frozen submap | 設計 submap lifecycle 與 constraint storage |
| M5 | Loop closure | Not Started | 尚未有 candidate generation / geometric verification | 先完成 submap 後再加入 loop candidate search |
| M6 | Pose graph backend | Not Started | 尚未有 graph optimization | 建立 node/edge 結構與最小化框架 |
| M7 | Online SLAM integration | In Progress | 已有單一 process frontend + mapping node | 之後加入 frontend/backend snapshot 與 result swap |
| M8 | Evaluation / Regression | In Progress | 已有 structured debug topic、monitor、CSV logging | 建立 replay script、ATE/RPE/latency 報表 |

## Current Summary

已完成：

- `my_slam` package 與 core / ROS adapter 邊界
- `SE(2)`、laser scan、occupancy grid、ray caster、scan inserter 的核心實作
- synthetic room / frontend / matcher 等單元測試
- pure mapping pipeline
- correlative matcher
- odometry prediction + matcher fallback + `map -> odom`
- `/my_slam/frontend_debug` 結構化 debug topic
- monitor + CSV 自動記錄
- `turtlebot_keyboard` 的手動控制與固定軌跡控制

尚未完成：

- replay / rosbag regression workflow
- continuous matcher 與 Jacobian tests
- keyframe / submap
- loop detection
- pose graph backend
- global relocalization

## Immediate Next Steps

先不要直接進 pose graph，先把現在 frontend 做穩。

建議順序：

1. 建立固定 replay / bag 測試流程
2. 用 `scripted` 模式累積多份 CSV
3. 比較 matcher 參數對 acceptance rate、score、correction 的影響
4. 補 frontier cases 與 regression tests
5. 穩定後再開始做 `submap`

## Implementation Boundary

保留：

- ROS 2 Jazzy：message、topic、rosbag、TF2、launch
- TurtleBot3 Gazebo：模型、感測器與測試世界
- RViz：顯示 scan、pose、map、constraints
- Eigen：矩陣與線性方程運算
- 專案內的 `turtlebot_keyboard`：發布 `/cmd_vel`

自己實作：

- `SE(2)` pose 運算與 Jacobian
- occupancy grid、inverse sensor model、ray tracing
- scan matching 與 pose prediction/fusion
- keyframe/submap 管理
- loop candidate search 與 geometric verification
- pose graph、Gauss-Newton/Levenberg-Marquardt 最佳化
- `map -> odom`、`/map` 和除錯資訊的發布

明確不使用 `slam_toolbox`、Cartographer、GMapping、Ceres、GTSAM 或 g2o。

## Development Flow

### 0. 固定輸入、座標系與評估方式

- 錄製固定 bag
- 定義 pose convention
- 建立不回灌演算法的 ground-truth 評估路徑

### 1. 純 odometry mapping

- 已完成 log-odds grid、ray tracing、scan insertion
- 目標是固定資料可重播、結果穩定

### 2. 局部 scan matching

- 已完成 correlative matcher 與 frontend
- 現在正在做可比較、可調參、可回歸分析的驗證流程

### 3. Continuous matcher

- 以 distance/likelihood field 做 sub-cell refinement
- 加 Jacobian、Gauss-Newton、robust loss

### 4. Keyframe 與 submap

- 引入 active / frozen submap
- 把直接寫單一 global map 改成 submap 累積

### 5. Loop closure

- candidate generation
- geometric verification
- false positive / false negative gate

### 6. Pose graph backend

- graph node / edge
- global optimization
- trajectory / map rebuild

### 7. Online SLAM 整合

- 前端與後端的 snapshot / result swap
- 長時間穩定性與記憶體控制

### 8. 評估與工程化

- ATE / RPE / loop gap
- latency、memory、accepted/rejected counts
- regression script 與固定 bag 對照

## Checklist

- [x] 建立 `my_slam` package 與 core/ROS adapter 邊界
- [ ] 錄製固定 `turtlebot3_world` bag 與 ground truth 評估資料
- [x] 完成 log-odds grid、ray tracing、scan insertion
- [x] 完成 correlative matcher 與 frontend fallback
- [x] 完成 `map -> odom`
- [x] 完成 frontend debug topic / monitor / CSV logging
- [x] 完成 manual / scripted controller
- [ ] 完成 replay regression workflow
- [ ] 完成 continuous matcher 與 Jacobian tests
- [ ] 完成 keyframe / submap
- [ ] 完成 loop detection / pose graph / map rebuild
