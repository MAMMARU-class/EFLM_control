# 参照再生

Ubuntu 22.04、ROS2 Humble。プロジェクト直下で実行する。

```bash
source /opt/ros/humble/setup.bash
sudo apt install libeigen3-dev libzip-dev python3-numpy
colcon build --symlink-install
source install/setup.bash
ros2 launch ./launch/tracking_ctrl.launch.py mode:=direct
ros2 launch ./launch/tracking_ctrl.launch.py mode:=position_pd
ros2 launch ./launch/tracking_ctrl.launch.py mode:=qp viewer:=false
ros2 launch ./launch/tracking_ctrl.launch.py mode:=qp mpc:=true mpc_hz:=50.0
```

C++ planner は Eigen3 と libzip を使用する。launch は初期状態の取得に trajectory.py と NumPy を使用する。
`position_pd` は保存トルクに関節角度・角速度の追従項を加える。左右の股関節は Kp=15 Nm/rad、Kd=0.55 Nm s/rad、膝関節は Kp=12 Nm/rad、Kd=0.45 Nm s/rad。指令はシミュレータのモータTN特性で制限される。`direct` と `position_pd` は `src/whole_body_controller/include/whole_body_controller/tracking_modes.hpp`、全身QPは `src/whole_body_controller/src/qp.cpp` に実装する。
reference でZIPのパスを指定する。既定の cycles:=0 は始動を一度再生し、その後は定常周期を無期限に反復する。cycles:=10 など正の値は指定周期数で終了する。
motion_planner は始動区間を一度再生し、定常周期を繰り返す。2 msごとに現在から12サンプルを配信する。
`mpc:=true` は実接触を2サンプルで確定し、単脚立脚中に別スレッドで離地までの床反力を更新する。離地時には実測足先位置・速度と予定着地位置・速度ゼロを境界条件として、参照遊脚に5次多項式の補正を加える。
適用までの遅延は delay_samples（既定4）。期限切れや非線形検査の失敗時には同一立脚の有効な計画、次に参照を使う。連続失敗が failure_limit（既定50）に達するとplannerを終了する。

motion_plan は Float64MultiArray。先頭は開始サンプル番号、以降は各時刻29値。トルク、関節角、角速度、足先位置・速度・加速度、床反力を各4値（左→右、股→膝またはx→z）、最後に次の着地脚（左0、右1）を格納する。
whole_body_controller は実接触を左右独立に判定する。

検証時は ground_truth/control_state に時刻、qpos 13値、qvel 13値、
左右各脚の接触・Fx・Fz、胴体支持トルクを送る。配列次元のlabelを通番に使い、
同じ通番の motor_commands を受けて4回積分する。指令待ち中はシミュレーション時刻を止める。
QPは4関節のトルクと左右の床反力を求める。接触加速度、摩擦、TN特性を制約とする。解けない周期にはTN制限した参照指令を使う。

## 上位プランナーを別PCで起動する場合

内部PCでシミュレータとWBCを起動する。

```bash
ros2 launch ./launch/tracking_ctrl.launch.py mode:=qp motion_planner:=false
```

外部PCでは同じROS_DOMAIN_IDと参照ZIPを使い、プロジェクト直下から実行する。

```bash
ros2 run motion_planner motion_planner --ros-args -p reference:="$PWD/src/reference/SLIP_base_traj.zip" -p mpc:=true
```
