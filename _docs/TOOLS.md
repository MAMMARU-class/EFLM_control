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

- 推定器を使う（既定）。
  ```bash
  ros2 launch ./launch/tracking_ctrl.launch.py mode:=qp mpc:=periodic state_source:=estimated
  ```

- MuJoCoの真値を制御に使う。
  ```bash
  ros2 launch ./launch/tracking_ctrl.launch.py mode:=qp mpc:=periodic state_source:=truth
  ```

- src/reference のZIP名で目標モーションを選択する。
  ```bash
  ros2 launch ./launch/tracking_ctrl.launch.py mode:=qp mpc:=periodic motion:=SLIP_base_traj
  ```

- 立脚MPCと遊脚再計画を有効にしてQP制御を起動する。
  ```bash
  ros2 launch ./launch/tracking_ctrl.launch.py mode:=qp mpc:=tracking
  ```

- 次回着地の周期復帰コストを使用してQP制御を起動する。
  ```bash
  ros2 launch ./launch/tracking_ctrl.launch.py mode:=qp mpc:=periodic
  ```

- MPCを無効にしてQP制御を起動する。
  ```bash
  ros2 launch ./launch/tracking_ctrl.launch.py mode:=qp mpc:=off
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

