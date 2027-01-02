# 参照再生

Ubuntu 22.04、ROS2 Humble。プロジェクト直下で実行する。

```bash
source /opt/ros/humble/setup.bash
sudo apt install git libeigen3-dev libzip-dev python3-numpy
colcon build --symlink-install
source install/setup.bash
ros2 launch ./launch/tracking_ctrl.launch.py mode:=direct
ros2 launch ./launch/tracking_ctrl.launch.py mode:=position_pd
ros2 launch ./launch/tracking_ctrl.launch.py mode:=qp viewer:=false
ros2 launch ./launch/tracking_ctrl.launch.py mode:=qp mpc:=tracking mpc_hz:=50.0
```

C++ planner は Eigen3 、libzip、qpOASES 3.2.1 を使用する。初回ビルド時に CMake が GitHub から固定コミットを取得する。オフラインでは colcon build に `--cmake-args -DFETCHCONTENT_SOURCE_DIR_QPOASES=/absolute/path/to/qpOASES` を指定する。launch は初期状態の取得に trajectory.py と NumPy を使用する。
`position_pd` は保存トルクに関節角度・角速度の追従項を加える。左右の股関節は Kp=15 Nm/rad、Kd=0.55 Nm s/rad、膝関節は Kp=12 Nm/rad、Kd=0.45 Nm s/rad。指令はシミュレータのモータTN特性で制限される。`direct` と `position_pd` は `src/whole_body_controller/include/whole_body_controller/tracking_modes.hpp`、全身QPは `src/whole_body_controller/src/qp.cpp` に実装する。
`src/reference/run.zip` を追加すると `motion:=run` または `motion:=run.zip` で選べる。省略時は SLIP_base_traj.zip。ZIP内の startup と steady は直下または同じ親フォルダに配置する。パス指定には `motion` の代わりに `reference` を使う。既定の cycles:=0 は始動を一度再生し、その後は定常周期を無期限に反復する。cycles:=10 など正の値は指定周期数で終了する。
motion_planner は始動区間を一度再生し、定常周期を繰り返す。2 msごとに現在から12サンプルを配信する。
`mpc:=tracking` と `mpc:=periodic` は実接触を2サンプルで確定し、単脚立脚中に別スレッドで離地までの床反力を更新する。離地時には実測足先位置・速度と予定着地位置・速度ゼロを境界条件として、参照遊脚に5次多項式の補正を加える。
適用までの遅延は delay_samples（既定4）。期限切れやQP失敗時には同一立脚の有効な計画、次に参照を使う。連続失敗が failure_limit（既定50）に達するとplannerを終了する。

motion_plan は Float64MultiArray。先頭は開始サンプル番号、以降は各時刻29値。トルク、関節角、角速度、足先位置・速度・加速度、床反力を各4値（左→右、股→膝またはx→z）、最後に次の着地脚（左0、右1）を格納する。
whole_body_controller は実接触を左右独立に判定する。

制御入力は control_state（既定は state_estimator、state_source:=truth で ground_truth/control_state に切替）。足先の水平位置・速度・加速度は胴体並進基準、鉛直成分は床基準。両MPCで水平重心運動は立脚足基準。検証時は ground_truth/control_state に時刻、qpos 13値、qvel 13値、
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
ros2 run motion_planner motion_planner --ros-args -p reference:="$PWD/src/reference/SLIP_base_traj.zip" -p mpc_mode:=tracking
```

## Kinodynamics MPC の検証

```bash
ros2 launch ./launch/tracking_ctrl.launch.py mode:=qp mpc:=tracking cycles:=15 viewer:=false
ros2 launch ./launch/tracking_ctrl.launch.py mode:=qp mpc:=off posture_weight:=0.45 cycles:=15 viewer:=false
```

launch の `mpc` は `off`（既定）、`tracking`、`periodic` から選ぶ。旧指定の true/false は tracking/off に対応する。ノード単体では文字列パラメータ `mpc_mode` を使う。

両MPCは14変数の床反力スプラインを最適化する。`tracking` では重心位置誤差の重みは `position_weight:=300000`、床反力誤差は1。着地速度から求めた残り力積と、同じ立脚での計画更新時の初期床反力を等式制約とする。実接触で計画の開始・破棄を決め、`phase_window:=0` では参照時刻を固定する。正の値で着地時に許す時刻補正幅を2 ms単位で指定できる。

WBC の関節加速度追従項は着地時の姿勢を安定させる。launch の `posture_weight:=auto` は MPC 有効時に0.45、無効時に0を使用する。重心位置・速度の追従はWBCに含めない。

終了時に世界座標での重心位置と合計床反力のRMS誤差、参照に対する接触不一致率、採否の内訳を表示する。時間とQP残差は先頭1万回、非線形機構残差は採用した先頭512計画を終了時に集計する。バネ残差は変位ゼロでの予圧反力を含む機構式の生の値。

### 周期復帰の比較

```bash
ros2 launch ./launch/tracking_ctrl.launch.py mode:=qp mpc:=periodic cycles:=15 viewer:=false
ros2 launch ./launch/tracking_ctrl.launch.py mode:=qp mpc:=periodic cycles:=15 viewer:=false test_force_time:=6.89 test_force_z:=-20
```

`periodic` では水平位置を立脚点基準で評価する。水平・鉛直の力積等式を外し、同一立脚中の初期床反力の等式を維持する。予定離地から次回着地までを放物運動として、残りの参照水平力積、着地時の参照鉛直速度・高さとの誤差を罰する。終端項は残り時間で割らない。水平速度は立脚足基準で評価する。世界座標での水平位置にはずれが蓄積しうる。

| launch 引数 | 周期復帰時の重み | 対象（SI単位） |
|---|---:|---|
| position_weight | 20000000 | 相対水平位置 |
| velocity_weight | 40000 | 立脚中の相対水平速度 |
| recovery_weight | 40000 | 残り水平力積による速度回復 |
| height_weight | 300000 | 重心高さ |
| fx_weight / fz_weight | 1 / 1 | 水平・鉛直床反力 |
| impulse_weight | 100 | 残り水平力積 |
| td_vz_weight | 20000 | 着地鉛直速度 |
| td_z_weight | 2000000 | 着地高さ |

`test_force_z` はMuJoCoの鉛直並進自由度に加える20 msの外力[N]で、既定値は0。付属参照では6.884 sが定常区間の着地予定時刻の一つ。終了時の `TD error` は定常区間の着地予定サンプルでの実測値と参照値の差であり、接触センサが反応した時刻とは異なる。最初の512件を表示し、RMSは定常区間全体を集計する。

### 重みの調整と評価方法

同一コスト1に相当する誤差は、床反力1 N、水平力積0.1 N s、着地鉛直速度約0.0071 m/s、着地高さ約0.71 mm。水平位置の重みは従来の1/4に下げた。これらは物理的な許容限界を示す値ではない。

終端項の寄与は `mpc:=periodic impulse_weight:=0 recovery_weight:=0 td_vz_weight:=0 td_z_weight:=0` と比較する。この条件では力積等式も無効のままとなる。外力試験では付属参照のサンプル3442で着地予定、3445から20 msの外力を加え、3549、3653、3760、3864の4回の着地予定時刻を比較する。


### 相対水平速度の回復

立脚足から見た重心速度を v とする。各再計画で遅延補償後の参照との差 e = v_ref − v を求め、残り水平力積 I に対して recovery_weight × ((I − I_ref)/m − e)² を加える。立脚中の各時刻でも相対速度の二乗誤差を評価する。参照力積を維持する項と併用し、摩擦・機構・モータ制約内で調整する。遊脚中に水平速度を積分せず、次の立脚で新たに観測する。滑り速度の変化と胴体速度の変化は区別できない。

付属参照の空中期に20 msだけ減速外力を加える例。終了時の TD error の vx はシミュレーション評価用の世界座標速度誤差。従来条件は position_weight:=80000000 velocity_weight:=0 recovery_weight:=0 を追加する。

```bash
ros2 launch ./launch/tracking_ctrl.launch.py mode:=qp mpc:=periodic cycles:=9 test_force_time:=6.80 test_force_x:=-25
```
