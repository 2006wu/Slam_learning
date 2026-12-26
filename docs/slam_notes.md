# SLAM 實驗紀錄

實作順序與架構以根目錄 [`README.md`](../README.md) 為準。本文件只記錄自己的 SLAM 實驗，不再保存 Cartographer、Slam Toolbox 或 Nav2 的啟動指令。

每次實驗至少記錄：

```text
日期：
版本/commit：
bag：
參數：
ATE / RPE / loop gap：
latency p50 / p95 / max：
accepted/rejected scans：
accepted/rejected loops：
觀察：
下一個假設：
```

只改一組變因，並用同一個 bag 和 baseline 比較。RViz 截圖可作除錯證據，但不能取代數值指標與 regression test。

## 2026-07-01：TurtleBot3 known-pose mapping baseline

```text
環境：TurtleBot3 Burger / turtlebot3_world / ROS 2 Jazzy
輸入：/scan，frame=base_scan，360 beams
pose：TF odom <- base_scan
輸出：/my_slam/map，frame=odom
map：400 x 400，resolution=0.05 m，origin=(-10, -10)

移動前：unknown=155676, free=3991, occupied=333
直行約 0.543 m 後：unknown=153888, free=5679, occupied=433

結果：scan、TF、SE2 transform、ray casting、log-odds update 和 ROS map
serialization 均能在 TurtleBot3 Gazebo 上連續運作，無 TF/invalid-scan warning。
限制：這是 odom-frame mapping；後續 shadow matcher correction 尚未回寫，因此不修正 odometry drift。
```

## 2026-07-01：Correlative matcher v1

```text
演算法：coarse-to-fine exhaustive correlative scan-to-map search
score：已觀測 cell 的 occupancy probability 平均，只使用 hit endpoints
拒絕條件：minimum score + minimum valid points
候選數：1898 / scan

synthetic：非對稱 landmarks pose recovery 通過
TurtleBot stationary score：約 0.96-0.98
support：約 323-334 / 360 beams
常見 correction：0-0.01 m，0-0.01 rad
低速旋轉後仍持續 accepted

初始 shadow publish rate：約 2.65 Hz
將 candidate rotation matrix 移出 beam loop 後：約 4.8 Hz
Gazebo /scan：約 4.5 Hz

狀態：此項為 shadow-mode baseline；後續 frontend 已開始套用 correction。
```

## 2026-07-01：Stateful frontend v1

```text
prediction：previous map pose * inverse(previous odom pose) * current odom pose
accepted match：使用 matched pose 更新地圖
rejected match：使用 predicted pose 更新地圖
TF ownership：my_slam 發布 map -> odom；Gazebo 發布 odom -> base

synthetic：初始化、frame-relative odom delta、drift recovery、shadow fallback 通過
production point_stride：3（完整 scan 仍用於 map insertion）
單一 node input /scan：約 4.04 Hz
單一 node output /my_slam/pose：約 4.08 Hz
support：約 117-119 sampled endpoints
低速曲線移動：持續 MATCH，score 約 0.95-0.99
map -> odom：持續發布並出現厘米級修正

限制：尚無 submap、continuous refinement、loop closure 與 pose graph。
```
