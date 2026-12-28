# ROS2

- ROS2シミュレーションを起動する。
  ```bash
  ros2 launch ./launch/simulation.launch.py
  ```

- CPG-RLの再生環境を起動する。
  ```bash
  ros2 launch ./launch/CPG-RL.launch.py
  ```

# SLIP

- SLIP運動を画面で再生する。
  ```bash
  /usr/bin/python3 SLIP_test/main.py --replay
  ```

- SLIP軌道と図を生成する。
  ```bash
  MPLBACKEND=Agg /usr/bin/python3 SLIP_test/main.py --export
  ```

- トルクQPで全身運動を生成する。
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
