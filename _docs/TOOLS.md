# ROS2 環境チェック

- ROS2シミュレーションを起動する。
  ```bash
  ros2 launch ./launch/simulation.launch.py
  ```

- CPG-RLの再生環境を起動する。
  ```bash
  ros2 launch ./launch/CPG-RL.launch.py
  ```

# ROS2 追従制御

- 立脚MPCと遊脚再計画を有効にしてQP制御を起動する。
  ```bash
  ros2 launch ./launch/tracking_ctrl.launch.py mode:=qp mpc:=true
  ```

- 追従制御再生(複数モード)
  ```bash
  ros2 launch ./launch/tracking_ctrl.launch.py mode:=mode
  ```
  mode
  direct...トルク再生
  position_pd...従来のトルク追従+位置pd
  qp...Whole-body QP control

# SLIP

- SLIP運動を画面で再生する。
  ```bash
  /usr/bin/python3 SLIP_test/main.py --replay
  ```

- SLIP軌道と図を生成する。
  ```bash
  MPLBACKEND=Agg /usr/bin/python3 SLIP_test/main.py --export
  ```

- トルクQPで全身運動を生成し、2か所の参照ZIPを更新する。
  ```bash
  /usr/bin/python3 SLIP_test/multi-body/torque.py
  ```

- 積分済みの全身運動を図で再生する。
  ```bash
  /usr/bin/python3 SLIP_test/multi-body/torque.py play
  ```

- 加速区間と定常20歩のトルクを生成し、MuJoCoで繰り返し再積分する。
  ```bash
  /usr/bin/python3 SLIP_test/multi-body/torque.py physics
  ```

- ROS2と同じ指令保持で物理積分する。
  ```bash
  /usr/bin/python3 SLIP_test/multi-body/torque.py --hold
  /usr/bin/python3 SLIP_test/multi-body/torque.py physics --hold
  ```

- 保存済みの関節角・トルク・ばね伸長をグラフ表示する。
  ```bash
  /usr/bin/python3 SLIP_test/multi-body/torque.py graph
  ```

