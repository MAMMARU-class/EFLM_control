# 02. CPG-RLのROS 2への移植・モデル動作検証

## 1. 目的

構築済みのROS 2 Humble / MuJoCo環境に既存の学習済みPPO制御器を接続し、機体モデルの動作を検証する。再学習、WBC、MPC、状態推定器の実装は本段階の対象外とする。

## 2. 構成

- `eflm_simulation`：物理演算、モータモデル、受動バネ、接触判定、真値配信。
- `eflm_rl_controller`：Python ROS 2ノード。観測生成、PPO推論、CPG、逆運動学、PD制御、残差トルク合成。
- 学習済みモデル：`ppo_{number}.zip`。
- 参照コード：`run_env.py`、`asymmetric_policy.py`、`play_run.py`、`train_run.py`。
- `jump_env.py` は機構寸法・角度オフセット・初期姿勢・モータ制限・バネ力の確認に必要。

```text
センサ・MuJoCo真値 → 観測生成 → PPO (100 Hz)
                                  ↓
                         CPG / IK / PD (500 Hz)
                                  ↓ + 残差トルク
                         /motor_commands (500 Hz)
                                  ↓
                         eflm_simulation (2000 Hz)
```

## 3. SubscribeするTopic

| Topic | 型 | 内容 | 周波数 |
|---|---|---|---|
| `/motor_states` | sensor_msgs/msg/JointState | 4モータの角度 [rad]・角速度 [rad/s] | 500 Hz |
| `/ground_truth/odom` | nav_msgs/msg/Odometry | 胴体高さ [m]　| 100 Hz以上 |
| `/imu/data` | | imuセンサの値(取り付け位置を考慮し、胴体の回転に、プログラム側で写像) | 500Hz |
| `/contact_states` | std_msgs/msg/UInt8MultiArray | 左右足の接地状態 [0,1] | 500 Hz |
| `/cmd_vel` | geometry_msgs/msg/Twist | linear.x：目標前進速度 [m/s] | 任意 |
| `/clock` | rosgraph_msgs/msg/Clock | シミュレーション時刻 | 物理演算に同期 |

`use_sim_time: true` を制御ノードに設定する。`/clock` はROSの時刻機構を利用し、独自購読は必須としない。

### 胴体状態

初期段階ではMuJoCo真値を回収する。ただしピッチ角速度、ピッチ角はIMUからとる。
将来的に、胴体高さを接地判定・運動学等による推定に置き換える。

旧コードの `d.qvel[2]`、`d.qpos[2]`、`d.body('body').xpos[2]` に対応する値を使用する。高さは全身重心ではなく旧モデルのbody原点の高さ。Odometryの姿勢・角速度の座標系、ピッチ符号、原点を旧モデルと照合する。

接地は旧コードと同じ足先接触（接触距離が0以下）を真値から判定する。足先以外の接触は別途転倒判定に利用できる。目標速度は旧環境の範囲（0.5 m/s以上）を前提とし、停止は別途安全処理とする。

## 4. PublishするTopic

### 4.1 制御指令

| Topic | 型 | 内容 | 周波数 |
|---|---|---|---|
| `/motor_commands` | std_msgs/msg/Float64MultiArray | PD＋残差トルク [Nm]、4要素 | 500 Hz |

配列順序は左Hip、左Knee（Leg）、右Hip、右Knee（Leg）。既存シミュレータの名称・符号・順序に合わせる。速度依存トルク制限はシミュレータ側で適用する。

### 4.2 デバッグ・解析

ユーザー指定の論理名前空間は `/cpg_rl/` とする。

| Topic | 型 | 内容 | 周波数 |
|---|---|---|---|
| `/cpg_rl/observation` | Float64MultiArray | Actor観測32要素 | 100 Hz |
| `/cpg_rl/action` | Float64MultiArray | Actor出力8要素 | 100 Hz |
| `/cpg_rl/cpg_info` | Float64MultiArray | 振幅・周波数・位相、左右計6要素 | 500 Hz |
| `/cpg_rl/desired_joint_positions` | Float64MultiArray | 目標関節角度4要素 [rad] | 500 Hz |
| `/cpg_rl/desired_foot_positions` | Float64MultiArray | 左右足先目標4要素 [m] | 500 Hz |
| `/cpg_rl/pd_torques` | Float64MultiArray | PD要求トルク4要素 [Nm] | 500 Hz |
| `/cpg_rl/residual_torques` | Float64MultiArray | 残差トルク4要素 [Nm] | 100 Hz |

上表の型はすべて `std_msgs/msg/Float64MultiArray`。`cpg_info` の配列順序は `[r_L, r_R, f_L, f_R, theta_L, theta_R]` とする（周波数Hz、位相rad、振幅無次元）。足先は `[x_L,z_L,x_R,z_R]`、胴体基準の旧CPG座標系とする。目標振幅の独立Topic・公開フィールドは設けない。ただし旧コードの振幅ダイナミクスに必要な内部入力 `mu` は削除しない。

## 5. Actor観測とAction

| Index (0始まり) | 観測 | 正規化 |
|---|---|---|
| 0 | 目標速度 | なし |
| 1 | ピッチ角速度 | なし |
| 2 | ピッチ角 | なし |
| 3 | 胴体高さ | なし |
| 4–7 | モータ角度 | なし |
| 8–11 | モータ角速度 | /20 |
| 12–13 | 接地状態 | 0/1 |
| 14–15 | CPG振幅 | なし |
| 16–17 | sin(theta) | なし |
| 18–19 | cos(theta) | なし |
| 20–21 | 振幅変化速度 | /75 |
| 22–23 | 周波数 | /4.5 |
| 24–27 | 前推論区間の平均PD要求トルク | /9 |
| 28–31 | 前推論区間の平均残差トルク | /3 |

Actorは前進・鉛直速度を直接使用しない。SB3のDict入力をそのまま使う場合はcritic_extra（2要素）も型・形状を合わせる。Actorのみ抽出する場合は不要。推論は deterministic=True とする。

Action 0–1: `mu = 1.5 + 0.5*u`、2–3: `f = 2.25*(1+u)`、4–7: `residual = 3*u` [Nm]。各uは[-1,1]。

## 6. 制御則と周期

| 処理 | 旧環境 | 新環境 |
|---|---:|---:|
| PPO推論・観測生成 | 100 Hz | 100 Hz |
| CPG更新 | 1000 Hz | 500 Hz |
| IK・PD | 1000 Hz | 500 Hz |
| モータ指令 | 1000 Hz相当 | 500 Hz |
| 物理演算 | XML依存 | 2000 Hz |

PPO出力は10 ms保持し、その間に5回の低レベル制御を実行する。前周期平均トルクは10 ms区間で集計する。

CPG：`ddr = 150*(37.5*(mu-r)-dr)`、`dtheta = 2*pi*f`。旧コードと同じ更新順序（dr、r、theta）を維持する。500 Hzの制御周期内でCPG積分のみ1 ms刻みを2回実行する案を初期実装とする。旧コードの数値積分応答を維持するための選択であり、IK・PDは500 Hzで実行する。

足先軌道：`x = -0.09*(r-1)*cos(theta)`、`z = -0.27 + (0.045 if sin(theta)>0 else 0.012)*sin(theta)`。

逆運動学：旧コードの基準バネ長における2048点のルックアップテーブルと線形補間を再利用する。角度オフセットと関節制限を保持する。

PD：`tau_PD = 55*(q_ref-q)-1.2*dq`。最終要求トルクは `tau_PD + residual`。

初期CPG状態：r=[1,1]、dr=[0,0]、theta=[0,pi]、f=[2.25,2.25]。前周期トルクはゼロ。シミュレータのリセット時には内部状態もリセットする。

## 7. 実装手順

1. 既存Topicの型、名前、配列順序、時刻、周波数を確認する。
2. シミュレータに接地真値配信を追加し、Odometryから旧Actorと等価な胴体状態を取得できるようにする。
3. `src/eflm_rl_controller` を `ament_python` パッケージとして作成する。
4. 旧PPOモデル、AsymmetricPolicy、観測生成、CPG、IK、PD・残差制御を移植する。旧RunEnvの物理演算・報酬・学習処理は移植しない。
5. 100 Hz推論・500 Hz制御のスケジューリングを実装する。未受信・古い状態・異常値・停止時にはゼロトルク等の安全処理を行う。
6. デバッグTopicを実装し、PlotJuggler等で比較できるようにする。
7. ルートの `launch/` にRL再生用launchを追加し、既存シミュレーションと接続する。専用bringupパッケージは作らない。
8. ワークスペースルートで `colcon build --symlink-install`、`source install/setup.bash` を実行する。
9. 旧環境と同じ初期状態・目標速度で観測、Action、CPG、関節角度、トルク、胴体運動を比較する。

## 8. 完了条件・未確認事項

- 32次元観測と8次元Actionが旧モデルと整合する。
- PPO 100 Hz、モータ指令500 Hzで動作し、デバッグTopicが取得できる。
- MuJoCo真値を使用して走行再生が可能である。
- 旧環境との違いを時系列で評価できる。
- `jump_env.py`、旧XMLの機構寸法、角度オフセット、初期姿勢、バネ力、T-N特性は未確認。バネ力の二重計上やトルク制限の重複を避ける。
- 500 Hz化による影響は未検証。必要に応じて旧1000 Hz条件で比較する。
- RLで走行できることのみでは物理モデルの正しさを保証しない。
