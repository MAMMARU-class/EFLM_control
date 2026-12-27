# EFLM Biped ROS 2 シミュレーション環境構築

## 1. 目的

第一段階として、ROS 2を介してモータにトルク指令を与え、
MuJoCo上でロボットを動作させるシミュレーション環境を構築する。

また、MuJoCoから取得した機体状態をROS 2のTopicとして配信し、
RViz2上で機体の運動を可視化できるようにする。

この段階では制御則の実装は行わず、ロボットを制御するための
基盤となるシステムの構築に集中する。

## 2. 開発環境

- OS：Ubuntu 22.04 LTS
- ROS：ROS 2 Humble
- 物理シミュレータ：MuJoCo
- 可視化：RViz2、MuJoCo Viewer
- 実装言語：C++
- ビルドシステム：ament_cmake
- ビルドツール：colcon
- 機体モデル：MJCF（XML）、URDF / Xacro
- メッシュ：STL
- 使用モータ：CubeMars AK60-6 V1.1 KV80（左右各2個、合計4個）
- モータ電源：DC 24 Vを設計基準とする。

既存のXMLおよびSTLファイルを利用する。

## 3. 基本方針

- MuJoCoを物理演算の主体とする。
- ROS 2を介して各モータにトルク指令を与える。
- MuJoCoから機体状態およびセンサ情報を取得する。
- 取得した情報をROS 2のTopicとして配信する。
- RViz2上で機体の状態を可視化する。
- MuJoCo Viewerによる直接的な可視化も可能とする。
- 将来的な実機とのインターフェース共通化を考慮する。
- 第一段階ではMPC、WBC、状態推定などは実装しない。
- 第一段階ではros2_controlを必須とせず、Topicによる直接的な通信を行う。

## 4. システム構成

### 4.1 全体構成

```text
Torque Command Publisher
          |
          | /motor_commands
          v
MuJoCo Interface Node
          |
          v
MuJoCo Physics Engine
          |
          +----------------------> MuJoCo Viewer
          |
          +--> /motor_states
          |
          +--> /joint_states
          |          |
          |          v
          |    robot_state_publisher
          |          |
          |          v
          |      /tf, /tf_static
          |
          +--> /ground_truth/odom
          |
          +--> /tf (world -> base_link)
          |
          +--> /imu/data
          |
          +--> /clock
                     |
                     v
                   RViz2
```

### 4.2 各要素の役割

| 要素 | 役割 |
| --- | --- |
| MuJoCo | 機体の動力学、接触、弾性要素、モータのシミュレーション |
| MuJoCo Interface Node | ROS 2とMuJoCo間の情報伝達 |
| MuJoCo Viewer | 物理シミュレーションの直接的な可視化 |
| robot_state_publisher | 関節状態に基づくリンク間TFの生成 |
| RViz2 | ROS 2上の機体状態およびセンサ情報の可視化 |
| Torque Command Publisher | 動作確認用のモータトルク指令生成 |

## 5. ディレクトリ構成

### 5.1 全体構成

```text
ros2_ws/
├── src/
│   ├── eflm_description/
│   │   ├── CMakeLists.txt
│   │   ├── package.xml
│   │   ├── mjcf/
│   │   │   ├── robot.xml
│   │   │   └── scene.xml
│   │   ├── urdf/
│   │   │   └── robot.urdf.xacro
│   │   ├── meshes/
│   │   └── rviz/
│   │       └── robot.rviz
│   │
│   ├── eflm_simulation/
│   │   ├── CMakeLists.txt
│   │   ├── package.xml
│   │   ├── include/
│   │   │   └── eflm_simulation/
│   │   │       ├── mujoco_interface.hpp
│   │   │       └── motor_model.hpp
│   │   ├── src/
│   │   │   ├── mujoco_interface.cpp
│   │   │   └── motor_model.cpp
│   │   └── config/
│   │       ├── simulation.yaml
│   │       └── ak60_6_v11_kv80.yaml
│   │
│   └── eflm_interfaces/
│       ├── CMakeLists.txt
│       ├── package.xml
│       └── msg/
│
├── launch/
│   └── simulation.launch.py
│
├── build/
├── install/
└── log/
```

Launchファイルは独立したROS 2パッケージとして管理せず、
ワークスペース直下のlaunchディレクトリに配置する。
model_informationというフォルダがあるが、必要な情報をすべて移行した後、削除して構わない。

eflm_interfacesについては、独自メッセージが必要になった段階で
作成するものとし、第一段階では必須としない。
フォルダの雛形のみ作成しておくこと。

### 5.2 パッケージの役割

| パッケージ | 役割 | 第一段階 |
| --- | --- | --- |
| eflm_description | 機体モデルおよび可視化設定 | 実装 |
| eflm_simulation | MuJoCoとROS 2の接続 | 実装 |
| eflm_interfaces | 独自メッセージ、サービスの定義 | 必要に応じて実装 |
| eflm_hardware | 実機のモータおよびセンサとの通信 | 対象外 |
| eflm_control | MPC、WBC、フィードバック制御 | 対象外 |
| eflm_estimation | 状態推定 | 対象外 |
| eflm_planning | 目標軌道生成 | 対象外 |

## 6. 機体モデル

### 6.1 MuJoCo用モデル

MJCFを物理シミュレーションにおける機体モデルの正本とする。

MJCFでは以下を定義する。

- リンク構造
- 質量および慣性テンソル
- 関節
- 関節可動範囲
- 閉リンク拘束
- 弾性要素
- モータ
- 接触形状
- 摩擦特性
- センサ
- 初期姿勢
- シミュレーション環境

EFLMの四節リンク機構については、必要に応じて
Equality Constraintを利用して閉リンク拘束を表現する。

既存のXMLおよびSTLを利用し、必要な要素を追加・修正する。

### 6.2 RViz用モデル

RViz2ではURDFまたはXacroを利用する。

URDFは物理演算には使用せず、機体構造および座標系の
可視化を目的として作成する。

URDFは木構造を前提とするため、閉リンク機構については
一部の拘束を省略し、木構造として表現する。

受動関節を含む各関節の状態をMuJoCoから取得し、
JointStateとして配信することで、閉リンク機構の運動を再現する。

MJCFとURDFでは以下を可能な限り共通化する。

- リンク名
- 関節名
- 関節軸
- 座標系
- STLファイル
- 機体寸法
- 関節角度の符号
- 関節角度の原点

### 6.3 モデルの役割分担

| 項目 | MuJoCo / MJCF | RViz / URDF |
| --- | --- | --- |
| リンク構造 | 必要 | 必要 |
| STL | 必要 | 必要 |
| 質量・慣性 | 必要 | 可視化には不要 |
| 関節 | 必要 | 必要 |
| 閉リンク拘束 | 必要 | 木構造として近似 |
| 弾性要素 | 必要 | 不要 |
| モータ | 必要 | 不要 |
| 接触判定 | 必要 | 不要 |
| 物理演算 | 実施 | 実施しない |

## 7. MuJoCo Interface Node

### 7.1 役割

MuJoCo Interface Nodeは、以下の処理を担当する。

- MJCFモデルの読み込み
- MuJoCoの初期化
- シミュレーションの実行
- モータトルク指令の受信
- モータトルク指令の反映
- モータ状態の取得
- 受動関節を含む全関節状態の取得
- 胴体位置および姿勢の取得
- センサ情報の取得
- ROS 2 Topicへの情報配信
- シミュレーション時刻の配信
- MuJoCo Viewerとの連携

### 7.2 モータの定義

左右の脚にそれぞれ2個のモータを持つ、合計4モータの
構成とする。使用するモータはすべて **CubeMars AK60-6 V1.1 KV80** とする。

各モータをMJCFのActuatorとして定義する。

```xml
<actuator>
    <motor name="left_hip_motor"
           joint="left_hip_joint"
           gear="1"/>

    <motor name="left_leg_motor"
           joint="left_leg_joint"
           gear="1"/>

    <motor name="right_hip_motor"
           joint="right_hip_joint"
           gear="1"/>

    <motor name="right_leg_motor"
           joint="right_leg_joint"
           gear="1"/>
</actuator>
```

上記の名称および伝達比は例であり、実際のXMLに合わせて設定する。

### 7.3 トルク指令の反映

ROS 2から受信したモータトルク指令を、
MuJoCoのmjData.ctrlに反映する。

```cpp
data->ctrl[actuator_id] = torque_command;
```

その後、物理演算を実行する。

```cpp
mj_step(model, data);
```

ActuatorのIDは固定値として直接指定するのではなく、
Actuator名から取得する。

なお、mjData.ctrlと実際の関節トルクの関係は、
Actuatorの種類、伝達比および伝達機構に依存する。

ROS 2上ではモータトルクをNm単位で扱うものとし、
必要な変換はMuJoCo Interface Node内部で行う。

### 7.4 トルク指令の処理

- モータ指令の更新周波数は500 Hzとする。
- 次の指令を受信するまでは直前の指令を保持する。
- 物理演算はモータ指令周期とは独立して実行する。
- 各モータに対してトルク上限および下限を設ける。
- 不正な指令値を受信した場合は適切に処理する。
- 指令が一定時間途絶えた場合はゼロトルクとする。
- 初期状態では全モータをゼロトルクとする。

トルク制限値および指令タイムアウト時間は、
設定ファイルから変更可能とする。

### 7.5 モータ仕様の参照資料

モータの仕様は、以下のローカルPDFに記載されている。

```text
/home/hibiki/UEC/lab/EFLM_control/_docs/cuvemars_robotic_motor_solution.pdf
```

実装時には必ずこのPDFを確認し、AK60-6 V1.1 KV80に該当する仕様表および特性曲線を参照する。KV140や他のバージョンの値を混用しない。PDFのページ番号、表・グラフの名称、単位、駆動電圧および採用値を設定ファイルのREADME等に記録する。

取得・確認する項目は以下のとおりとする。

| 項目 | 用途 |
| --- | --- |
| 定格電圧・試験電圧 | トルク–速度特性の適用条件 |
| 減速比 | モータ軸と出力軸の換算 |
| 定格・最大トルク | 連続運転能力・瞬時トルク制限 |
| 定格・最大電流 | 電流制限の確認 |
| 無負荷・定格回転速度 | 速度特性の確認 |
| トルク–回転速度特性 | 速度依存トルク制限 |
| トルク定数・電流–トルク特性 | 電流・トルクの換算 |
| ロータ慣性 | 出力軸への反射慣性 |
| バックドライブトルク・摩擦 | 摩擦モデルの初期設定 |
| 質量・外形寸法 | 既存機体モデルとの整合性確認 |

資料にない値は未確認として扱い、他型式の値を推測で採用しない。グラフから読み取った値は近似値として区別する。

### 7.6 モータモデル

第一段階では、減速機出力軸を基準としたトルク制御モデルを構築する。ROS 2上のモータ角度、角速度およびトルクも原則として減速機出力軸基準とする。実際の関節との間に別の伝達機構は存在しない。

- 最大トルク制限：MJCFの `ctrlrange` / `forcerange` とC++側の制限処理で実現する。gearによる換算を考慮する。
- トルク–回転速度特性：PDFの特性曲線を数値化し、C++側で区分線形補間する。物理演算の各ステップで現在の出力軸速度に応じて保持中の指令を制限する。
- 反射慣性：ロータ慣性がモータ軸基準で与えられる場合、減速比を N として J_ref = N² J_m を計算する。直接駆動される出力軸座標ではMJCFの `armature` を利用する。既存モデルへの二重計上を避ける。
- 摩擦：MJCFの `frictionloss` および `damping` を利用する。バックドライブトルクはクーロン摩擦と同一ではないため、初期近似として扱う。
- 定格トルクとピークトルクを区別する。熱モデルを実装しない段階ではピークトルクの持続可能時間を保証しない。
- 駆動側と回生・制動側の制限を区別する。制動側の特性が不明な場合は仮定を明示し、実機で検証する。

モータ指令は500 Hzで更新し、速度依存制限は2000 Hzの物理演算周期で更新する。指令値、制限後の発生トルク、関節に伝達されるトルクを区別する。

モータ固有のパラメータは `eflm_simulation/config/ak60_6_v11_kv80.yaml` にまとめ、4個のモータで共通利用する。モータモデルは `motor_model.hpp` および `motor_model.cpp` に分離し、将来的に制御器のトルク制約にも利用できる構成とする。

最初は固定トルク制限で通信・動作を確認し、その後に速度依存制限、反射慣性および摩擦を追加する。電流制御応答、通信遅延、電気回路、FOCおよび熱モデルは第一段階の必須要件としない。

## 8. ROS 2 Topic

### 8.1 Topic一覧

| Topic | Message Type | 方向 | 内容 |
| --- | --- | --- | --- |
| /motor_commands | std_msgs/msg/Float64MultiArray | Subscribe | モータトルク指令 |
| /motor_states | sensor_msgs/msg/JointState | Publish | モータ状態 |
| /joint_states | sensor_msgs/msg/JointState | Publish | 全関節状態 |
| /ground_truth/odom | nav_msgs/msg/Odometry | Publish | 胴体の真値状態 |
| /imu/data | sensor_msgs/msg/Imu | Publish | IMU情報 |
| /tf | tf2_msgs/msg/TFMessage | Publish | 動的座標変換 |
| /tf_static | tf2_msgs/msg/TFMessage | Publish | 静的座標変換 |
| /clock | rosgraph_msgs/msg/Clock | Publish | シミュレーション時刻 |

第一段階ではROS 2の標準メッセージを使用する。

将来的に必要となった場合は、eflm_interfacesに
独自メッセージを定義する。

### 8.2 モータ指令

/motor_commandsでは、各モータの目標トルクを配信する。

単位はNmとする。

暫定的に以下の順序とする。

```text
data[0] : Left Hip Motor
data[1] : Left Leg Motor
data[2] : Right Hip Motor
data[3] : Right Leg Motor
```

モータの名称、配列順序および対応するActuatorについては、
設定ファイルで管理する。

### 8.3 モータ状態

/motor_statesでは、駆動モータの状態を配信する。

- モータ名
- モータ角度 [rad]
- モータ角速度 [rad/s]
- モータ発生トルク [Nm]

指令トルクと実際の発生トルクは区別する。

### 8.4 関節状態

/joint_statesでは、駆動関節および受動関節の状態を配信する。

- 関節名
- 関節位置
- 関節速度
- 関節に作用する力またはトルク

回転関節の場合：

- 位置：rad
- 速度：rad/s
- トルク：Nm

URDFに定義された関節名と一致させる。

### 8.5 胴体状態

/ground_truth/odomでは、MuJoCoから取得した
胴体の真値状態を配信する。

- 胴体位置
- 胴体姿勢
- 胴体並進速度
- 胴体角速度

真値状態と、将来的に状態推定器から出力される状態は
区別して扱う。

## 9. シミュレーション周期

### 9.1 基本設定

| 処理 | 周波数 | 周期 |
| --- | ---: | ---: |
| MuJoCo物理演算 | 2000 Hz | 0.5 ms |
| モータトルク指令 | 500 Hz | 2 ms |
| モータ状態配信 | 500 Hz | 2 ms |
| IMU情報配信 | 500 Hz | 2 ms |
| JointState配信 | 100 Hz | 10 ms |
| 胴体状態・TF配信 | 100 Hz | 10 ms |
| MuJoCo Viewer | 60 Hz | 約16.7 ms |
| RViz2表示 | 30 Hz | 約33.3 ms |

各周波数は設定ファイルから変更可能とする。

### 9.2 物理演算とモータ指令の関係

MuJoCoの物理演算は2000 Hz、
モータトルク指令の更新は500 Hzとする。

したがって、1回のモータ指令更新に対して
4回の物理演算を行う。

```text
Time [ms]    0    0.5    1.0    1.5    2.0    2.5    3.0    3.5    4.0

Physics      |-----|------|------|------|------|------|------|------|
             2000 Hz

Torque       |--------------------------|---------------------------|
             500 Hz
```

モータ指令の更新間隔では、直前の指令値を保持する
Zero-Order Holdを用いる。

物理演算周期については、弾性機構および接触条件に対する
数値安定性を確認した上で変更する。

### 9.3 シミュレーション時刻

MuJoCo内部のシミュレーション時刻を基準とし、
/clockを通じてROS 2に配信する。

各ROS 2ノードでは必要に応じてuse_sim_timeを有効にする。

物理演算および状態配信の周期は、
原則としてシミュレーション時刻を基準に管理する。

MuJoCo ViewerおよびRViz2の描画処理は、
物理演算を阻害しない構成とする。

## 10. センサ

### 10.1 第一段階で扱うセンサ情報

- モータ角度
- モータ角速度
- モータ発生トルク
- 受動関節角度
- 受動関節角速度
- IMU
- 胴体位置および姿勢の真値
- 胴体速度および角速度の真値

### 10.2 将来的に追加するセンサ情報

- 足先接触状態
- 床反力
- 足先位置および速度
- バネ変位
- バネ反力
- モータ消費電力
- その他の実機搭載センサ

第一段階ではセンサノイズや通信遅延などは考慮せず、
基本的な動作確認を優先する。

## 11. 座標系

### 11.1 基本構成

```text
world
└── base_link
    ├── left_leg
    │   └── ...
    └── right_leg
        └── ...
```

- world：シミュレーションの固定座標系
- base_link：ロボットの胴体座標系
- その他：各リンクの座標系

### 11.2 TFの生成

worldからbase_linkへのTFは、
MuJoCoから取得した胴体位置および姿勢に基づいて生成する。

base_linkから各リンクへのTFは、
robot_state_publisherによって生成する。

robot_state_publisherには以下を入力する。

- robot_description
- /joint_states

同一のTFを複数のノードから重複して配信しない。

### 11.3 座標系の統一

ROS 2の座標系はREP-103に準拠する。

- X軸：前方
- Y軸：左方
- Z軸：上方

MuJoCoとURDFの座標系が異なる場合は、
MuJoCo Interface Node内部で変換する。

## 12. 設定ファイル

simulation.yamlにシミュレーションに関する設定をまとめる。

設定項目の例を以下に示す。

```yaml
mujoco_interface:
  ros__parameters:
    use_sim_time: true

    physics_frequency: 2000.0
    motor_command_frequency: 500.0
    motor_state_frequency: 500.0
    imu_frequency: 500.0
    joint_state_frequency: 100.0
    odometry_frequency: 100.0
    tf_frequency: 100.0
    viewer_frequency: 60.0

    enable_viewer: true

    motor_names:
      - left_hip_motor
      - left_leg_motor
      - right_hip_motor
      - right_leg_motor
```

その他、以下の項目についても設定可能とする。

- MJCFファイルのパス
- モータ名とActuator名の対応
- 関節名の対応
- モータトルク制限
- モータ仕様設定ファイルのパス
- 速度依存トルク制限の有効・無効
- 指令タイムアウト時間
- 初期姿勢
- 初期位置
- 重力加速度
- Viewerの有効・無効
- センサ配信の有効・無効
- シミュレーションの実時間倍率

具体的な設定値は実際の機体モデルに合わせて決定する。

## 13. Launchファイル

ワークスペース直下のlaunchディレクトリに、
simulation.launch.pyを作成する。

Launchファイルから以下を起動する。

- MuJoCo Interface Node
- robot_state_publisher
- RViz2

必要に応じて、MuJoCo Viewerも起動する。

Launchファイルには以下の設定を持たせる。

- 使用するMJCFファイル
- 使用するURDF / Xacroファイル
- 使用するsimulation.yaml
- 使用するRViz設定ファイル
- MuJoCo Viewerの有効・無効
- RViz2の有効・無効
- use_sim_time

ワークスペースのルートディレクトリから、
以下のコマンドで起動できるようにする。

```bash
source /opt/ros/humble/setup.bash
source install/setup.bash

ros2 launch ./launch/simulation.launch.py
```

## 14. 動作確認

### 14.1 シミュレーションの起動

```bash
colcon build --symlink-install

source install/setup.bash

ros2 launch ./launch/simulation.launch.py
```

MuJoCo ViewerおよびRViz2に機体が表示されることを確認する。

### 14.2 モータトルク指令

別のターミナルから、以下のようにモータトルク指令を配信する。

```bash
ros2 topic pub -r 500 /motor_commands \
  std_msgs/msg/Float64MultiArray \
  "{data: [0.5, 0.0, 0.5, 0.0]}"
```

各モータに対応したトルクが入力され、
MuJoCo上で機体が動作することを確認する。

また、RViz2にも同じ運動が反映されることを確認する。

### 14.3 状態の取得

```bash
ros2 topic echo /motor_states
```

```bash
ros2 topic echo /joint_states
```

```bash
ros2 topic echo /imu/data
```

```bash
ros2 topic echo /ground_truth/odom
```

### 14.4 配信周波数の確認

```bash
ros2 topic hz /motor_commands
ros2 topic hz /motor_states
ros2 topic hz /joint_states
ros2 topic hz /imu/data
```

CLIからの500 Hz配信は動作確認用とする。
実際の配信周期およびジッタを確認し、必要に応じて
専用のC++テストノードを作成する。

### 14.5 TFの確認

```bash
ros2 run tf2_tools view_frames
```

TFの接続関係に問題がないことを確認する。

## 15. 実装順序

| Stage | 実装内容 | 完了条件 |
| --- | --- | --- |
| 1-1 | 既存MJCF・STLの確認 | MuJoCo単体で機体を読み込める |
| 1-2 | Actuatorの定義 | 各モータに個別にトルクを入力できる |
| 1-3 | MuJoCo Interface Nodeの作成 | ROS 2経由でトルクを入力できる |
| 1-4 | モータ状態の取得 | モータ角度・速度・トルクを取得できる |
| 1-5 | 全関節状態の取得 | 受動関節を含む状態を配信できる |
| 1-6 | URDF / Xacroの作成 | RViz2上で機体を表示できる |
| 1-7 | TFの接続 | MuJoCoとRViz2の機体運動が一致する |
| 1-8 | センサ情報の配信 | IMUおよび胴体状態を取得できる |
| 1-9 | Launchファイルの作成 | 1コマンドで環境全体を起動できる |
| 1-10 | 動作検証 | トルク指令に対する機体応答を確認できる |
| 1-11 | AK60-6 V1.1 KV80のモータ特性実装 | 仕様資料に基づくトルク制限・速度特性・確認可能な慣性と摩擦を反映し、単体試験で検証できる |

## 16. 第一段階の完了条件

以下の条件をすべて満たした時点で、第一段階を完了とする。

- [ ] MuJoCo上でEFLM Bipedのモデルを読み込める。
- [ ] 閉リンク機構および弾性機構が正常に動作する。
- [ ] 4個のモータに対して独立にトルク指令を与えられる。
- [ ] ROS 2経由で500 Hzのモータ指令を処理できる。
- [ ] モータ角度、角速度、発生トルクを取得できる。
- [ ] 受動関節を含む全関節状態を取得できる。
- [ ] 胴体位置および姿勢を取得できる。
- [ ] IMU情報を取得できる。
- [ ] MuJoCo Viewerで機体の運動を確認できる。
- [ ] RViz2で機体の運動を確認できる。
- [ ] MuJoCoとRViz2の機体状態が一致する。
- [ ] 指令停止時にモータトルクがゼロになる。
- [ ] シミュレーション環境全体を1コマンドで起動できる。
- [ ] 指定PDFからAK60-6 V1.1 KV80の仕様を確認し、採用値と出典を記録している。
- [ ] 速度依存トルク制限が正しく動作し、確認可能な反射慣性・摩擦がモデルに反映されている。
- [ ] 未確認のモータ特性および近似条件が明記されている。

## 17. 将来的なシステム構成

第一段階の完了後、以下の構成への拡張を検討する。

```text
Offline Trajectory Generation
              |
              v
       Kinodynamics MPC
              |
              v
       Multi-body WBC
              |
              | /motor_commands
              | 500 Hz
              |
       +------+------+
       |             |
       v             v
    MuJoCo        Hardware
   Interface      Interface
       |             |
       v             v
   Simulation     Real Robot
       |             |
       +------+------+
              |
              v
       State Estimation
              |
              +----> MPC / WBC
```

シミュレーションと実機のモータ指令およびセンサ情報の
インターフェースを共通化することで、制御器を変更せずに
シミュレーションと実機を切り替えられる構成を目指す。

ただし、第一段階ではこれらの制御器および状態推定器の
実装は行わない。
