# 参照再生

Ubuntu 22.04、ROS2 Humble。プロジェクト直下で実行する。

```bash
source /opt/ros/humble/setup.bash
/usr/bin/python3 -m pip install --target .control_deps --no-deps osqp==0.6.7.post3 qdldl==0.1.9.post1 mujoco==3.17.0
colcon build --symlink-install
source install/setup.bash
ros2 launch ./launch/tracking_ctrl.launch.py mode:=direct
ros2 launch ./launch/tracking_ctrl.launch.py mode:=position_pd
ros2 launch ./launch/tracking_ctrl.launch.py mode:=wbc viewer:=false
```

Python側はNumPy、SciPy、MuJoCo Pythonの依存パッケージを使用する。
`position_pd` は保存トルクに関節角度・角速度の追従項を加える。左右の股関節は Kp=15 Nm/rad、Kd=0.55 Nm s/rad、膝関節は Kp=12 Nm/rad、Kd=0.45 Nm s/rad。指令はシミュレータのモータTN特性で制限される。`direct` と `position_pd` は `src/whole_body_controller/tracking_modes.py`、全身QPは `src/whole_body_controller/wbc.py` に実装する。
reference でZIPのパスを指定する。既定の cycles:=0 は始動を一度再生し、その後は定常周期を無期限に反復する。cycles:=10 など正の値は指定周期数で終了する。
motion_planner は始動区間と左右を含む定常1周期を別々に保持し、motion_plan に始動区間を一度、その後は適用開始サンプル番号付きで次の定常周期を配信する。世界座標の胴体・重心・足先には周期ごとの前進変位を加える。
WBCは次の計画が届くまで該当状態を保留し、期限外の参照を使わない。統計は直近1秒間を対象とする。両脚接触開始時は左を優先してフェーズを表示する。
whole_body_controller は実接触を左右独立に判定する。

検証時は ground_truth/control_state に時刻、qpos 13値、qvel 13値、
左右各脚の接触・Fx・Fz、胴体支持トルクを送る。配列次元のlabelを通番に使い、
同じ通番の motor_commands を受けて4回積分する。指令待ち中はシミュレーション時刻を止める。
指令誤差はモーター制限前。床反力は各指令更新直前の足先接触から取得する。
全身QPは関節加速度、トルク、接触力、閉リンク反力を同時に求める。
接触点の加速度、可動端での減速、重心・足先・姿勢・床反力追従はソフト制約。
重心加速度にはJdq/dtのうちJ×関節加速度の項を使用する。

## 上位プランナーを別PCで起動する場合

内部PCでシミュレータとWBCを起動する。

```bash
ros2 launch ./launch/tracking_ctrl.launch.py mode:=wbc motion_planner:=false
```

外部PCでは同じROS_DOMAIN_IDと参照ZIPを使い、プロジェクト直下から実行する。

```bash
/usr/bin/python3 src/motion_planner/motion_planner.py src/reference/SLIP_base_traj.zip 0
```

最後の引数は定常周期数。両PCで同じ値を使う。motion_planner は実接触を受信して区間ごとに計画を発行し、whole_body_controller は500 Hzで計画を評価する。区間境界では次の計画の受信までシミュレーションが待機する。
