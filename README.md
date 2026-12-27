#EFLM control

Ubuntu 22.04 / ROS 2 Humble で、ワークスペース直下から実行する。
colcon、ament_cmake、xacro、robot_state_publisher、rviz2、freeglut3-dev、
python3-pip、python3-yaml と ROS 標準メッセージが必要。
初回のみ次のコマンドで C++ SDK を展開する。Python バインディングは使用しない。

```bash
/usr/bin/python3 -m pip install --target .sdk --python-version 3.11 --no-deps --only-binary=:all: mujoco-core==4.0.1
```

```bash
source /opt/ros/humble/setup.bash
colcon build --symlink-install
source install/setup.bash
ros2 launch ./launch/simulation.launch.py
```

画面なしの場合は末尾に `enable_viewer:=false enable_rviz:=false` を追加。
設定は src/eflm_simulation/config/ 以下。launch 引数 config、motor_config、
mjcf、urdf、rviz_config、use_sim_time で変更可能。RVizの描画周期は
robot.rviz の Frame Rate で設定する。元モデルは model_information に保管。
ROS 用の正本は src/eflm_description/mjcf/scene.xml。形状変更時は URDF も更新する。

初期指令はゼロで機体は倒れる。別端末で同じ環境を読み込み、
左股・左膝・右股・右膝の順に出力軸 Nm を送る。

```bash
source /opt/ros/humble/setup.bash
source install/setup.bash
ros2 topic pub -r 500 /motor_commands std_msgs/msg/Float64MultiArray '{data: [0.5, 0.0, 0.5, 0.0]}'
```

停止後50 ms（シミュレーション時間）で指令を解除する。
/motor_states の effort は発生トルク、/joint_states はアクチュエータ・受動力・
外部入力・拘束力の一般化力の和。ばね直動軸は m、m/s、N。
/imu/data は左右の股関節の中点から胴体上方65.695 mmの imu_link で計測する。X前方、Y左方、Z上方。/ground_truth/odom は base_link 原点を使用する。

単体試験は `ctest --test-dir build/eflm_simulation`。
通信試験は両端末で起動前に同じ専用 ROS_DOMAIN_ID を設定し、
起動中に `/usr/bin/python3 src/eflm_simulation/test/smoke.py` を実行する。
試験は4軸にトルクを送信する。

胴体ピッチの目標は水平（0 rad）。simulation.yaml の pitch_kp、pitch_ki、pitch_kd で外部支持トルクを調整する。物理ステップごとに上限なしで適用する。base_offset の第3成分は初期偏差を指定する。
