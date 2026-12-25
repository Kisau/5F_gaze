# native_nav2 地圖的 Gazebo Sim 場景

## 從 GitHub 取得後設定

此倉庫包含桌機模擬所需的地圖、Gazebo 場景、Nav2 設定與啟動程式。原始 AGX 專案由 `setup_desktop.sh` 下載固定版本 `a0120fe`，ROS 建置目錄與執行紀錄不納入 Git。電腦需先安裝 ROS 2 Humble、Gazebo Sim 6、`ros_gz_bridge`、Nav2、`colcon`、Pillow 與 PyYAML。進入本倉庫後執行：

```bash
./setup_desktop.sh
source /opt/ros/humble/setup.bash
source desktop_install/setup.bash
ros2 launch desktop_nav2.launch.py enable_motion:=true
```

若要執行原專案的六站路線，在另一個終端機載入相同兩份 `setup.bash`，依下方「執行 AGX 的完整 `my_patrol.yaml`」章節啟動巡邏。

來源：[Kisau/native_nav2](https://github.com/Kisau/native_nav2)，本機快照 `a0120fe`。使用原始地圖及使用者標註圖產生的 `map_edited.pgm`；六條紅線補為牆、三個紫框內的牆格刪除。原始地圖保留在 `upstream_native_nav2`。編輯後的牆格合併為 859 個 3 m 高碰撞盒。場景大小 43.2 × 39.1 m，解析度 0.05 m。

`gazebo_map.sdf` 含地板、牆、四輪差速車和 2D 雷射。車體盒 0.46 × 0.39 m、輪半徑 0.072 m、實際左右輪距 0.35 m，雷射約在地面上 0.38 m，參照上游的系統架構文件。Gazebo 差速插件的有效輪距設為 0.50 m，以補償四輪原地轉向的側滑；驗證時實際轉角約 0.625 rad、里程計約 0.660 rad。上游實際 URDF 位於另一個未隨倉庫提供的 `u_corridor_patrol` 套件，因此這裡是按記載尺寸建立的簡化模擬車，不是完整實車模型。

## 桌機 Nav2 對應版

AGX 的資料流是 `X10 → AMCL/Costmap → Nav2 → velocity_relay → WheelTec UART`。桌機版對應為 `Gazebo 2D LiDAR → AMCL/Costmap → Nav2 → 原專案 velocity_relay → Gazebo 差速車`。`desktop_sim_io.py` 將 Gazebo 雷射 frame 轉為 `laser_link`，並由里程計發布 `odom → base_link` TF。`desktop_nav2.launch.py` 使用 Humble 的 `behavior_server` 和重新產生的 `desktop_nav2_params.yaml`；原專案的巡邏管理器與速度保護程式仍由 `u_corridor_nav2` 套件提供。

桌機預設控制器已改為 **Regulated Pure Pursuit**。在同一張地圖的 16 m 直線測試中，原 DWB 設定中段角速度正負切換 208 次；Pure Pursuit 兩次測試皆為 0 次，且短距離往返 2/2 目標成功。Pure Pursuit 也完成完整 6 站加返回起點路線，7/7 目標成功，耗時約 868 秒。資料、比較圖與測試限制見 `straight_experiments/report.md`。DWB 基準參數保留在 `desktop_nav2_dwb_baseline.yaml`，AGX 原專案與地圖未修改。

桌機已安裝 Nav2；如在另一台 Ubuntu 22.04 / ROS Humble 電腦重現，需安裝：

```bash
sudo apt update
sudo apt install ros-humble-navigation2 ros-humble-nav2-bringup
```

原專案套件已在本資料夾建置。先關閉其他 Gazebo／bridge／relay 程序，再啟動整套系統：

```bash
cd /home/ee720a/Desktop/5F/5F_gaze
source /opt/ros/humble/setup.bash
source desktop_install/setup.bash
ros2 launch desktop_nav2.launch.py enable_motion:=false
```

確認 Nav2 lifecycle、地圖、AMCL 定位與 RViz 畫面後，以 `enable_motion:=true` 啟動，才會讓 Nav2 控制車輪。另一個終端機用同樣的 `source` 指令後，可執行短距離往返巡邏：

```bash
/usr/bin/python3 desktop_patrol.py --check
/usr/bin/python3 desktop_patrol.py --arm
```

短路線由地圖座標 `(6.108, 0.1)` 前往 `(6.7, 0.1)` 再返回；已檢查沿線地圖格為 free、離最近牆約 1.06–1.15 m。2026-12-24 在本桌機完成端到端驗證：兩個 NavigateToPose 目標皆成功，巡邏約 30.25 秒，停車後 relay 輸出零速度。記錄在 `desktop_patrol_runs.jsonl`。桌機版將轉向上限調至 0.3 rad/s、進度檢查時間調至 90 秒；AGX 原始參數保留不變。

### 執行 AGX 的完整 `my_patrol.yaml`

先關閉任何既有的 Gazebo、ROS bridge、Nav2 與巡邏程序。第一個終端機啟動整套系統，等看到 `Managed nodes are active`：

```bash
cd /home/ee720a/Desktop/5F/5F_gaze
source /opt/ros/humble/setup.bash
source desktop_install/setup.bash
ros2 launch desktop_nav2.launch.py enable_motion:=true
```

第二個終端機載入相同環境後檢查並執行路線：

```bash
cd /home/ee720a/Desktop/5F/5F_gaze
source /opt/ros/humble/setup.bash
source desktop_install/setup.bash
ROUTE="$PWD/upstream_native_nav2/src/u_corridor_nav2/config/my_patrol.yaml"
/usr/bin/python3 desktop_patrol.py --route "$ROUTE" --check
/usr/bin/python3 desktop_patrol.py --route "$ROUTE" --preflight
/usr/bin/python3 desktop_patrol.py --route "$ROUTE" \
  --output "$PWD/desktop_full_patrol_runs.jsonl" --arm
```

`--arm` 才會送 Nav2 目標；不需手動在 RViz 設初始姿態，桌機啟動程式會以 Gazebo 生成位置初始化 AMCL。要中斷巡邏，於第二個終端機按 Ctrl+C，程式會取消當前目標；結束模擬後於第一個終端機按 Ctrl+C。
`--preflight` 只檢查目前的 AMCL、TF、雷射、里程計、速度保護與 Nav2 Action，成功時顯示 `Preflight OK`。同一時間只能有一套 `desktop_nav2.launch.py` 在執行；重複啟動會讓兩個 `velocity_relay` 同時發布 `/cmd_vel`，巡邏會以 `publisher_conflict` 停止。可用 `ros2 topic info /cmd_vel -v` 確認 `Publisher count: 1`。

2026-12-24 完整測試結果：6 個 checkpoint 加返回起點，共 7 個目標皆成功，耗時 842 秒，Gazebo 最終車位約 `(6.22, 0.18)`，記錄在 `desktop_full_patrol_corrected_runs.jsonl`。第一次完整測試曾因車輪模型轉向／直行方向錯誤造成里程計與真實位置分離，巡邏在第 2 站因 `amcl_uncertain` 安全停止；修正車輪軸與有效輪距後重跑成功。原專案與實車參數未更動。

## 重建場景

重新套用標註與重建場景：

```bash
cd /home/ee720a/Desktop/5F/5F_gaze
/usr/bin/python3 apply_map_annotations.py
python3 generate_world.py
```

## 啟動與測試

在三個終端機依序執行。這台電腦的 ROS Humble 應使用 `/usr/bin/python3`，不要用 Anaconda 的 Python 3.13 執行 ROS 腳本。

```bash
cd /home/ee720a/Desktop/5F/5F_gaze
ign gazebo -r gazebo_map.sdf
```

```bash
ros2 run ros_gz_bridge parameter_bridge \
  /cmd_vel@geometry_msgs/msg/Twist]ignition.msgs.Twist \
  /odom@nav_msgs/msg/Odometry[ignition.msgs.Odometry \
  /gazebo/scan@sensor_msgs/msg/LaserScan[ignition.msgs.LaserScan
```

```bash
cd /home/ee720a/Desktop/5F/5F_gaze
/usr/bin/python3 desktop_sim_io.py
```

另開一個終端機執行直行測試：

```bash
cd /home/ee720a/Desktop/5F/5F_gaze
/usr/bin/python3 test_drive_fsm.py
```

測試狀態為 `WAIT_SENSORS → DRIVE_FORWARD → PASS/FAIL`。雷射前方小於 0.65 m、感測器逾時或總測試超過 50 秒時停止。通過標準是里程計前進 0.40 m。已在此桌機執行通過，結果 0.4045 m，停止前方量測 2.71 m。`/odom` 的起點是車子生成處，不是地圖座標 `(0,0)`。

## 桌機環境

- 已有 Ubuntu 22.04、ROS 2 Humble、Gazebo Sim 6（Fortress）、`ros_gz_bridge`、RViz 2、Pillow、PyYAML。
- 已驗證 Gazebo 車體、雷射、里程計、TF、原專案速度保護、AMCL、Nav2 與短距離往返巡邏。
- 上游 Jetson 專案使用 ROS 2 Foxy、X10 實體雷射驅動、WheelTec UART bridge 和外部車體 URDF；其原始 launch 不能直接在這台 Humble 桌機執行。要接完整 Nav2，需安裝 Humble Nav2 並建立模擬專用 launch 與參數。
