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

- SLIP軌道を全身参照軌道へ写像する。
  ```bash
  cd SLIP_test/multi-body && OPENBLAS_NUM_THREADS=1 /usr/bin/python3 mapping.py
  ```

- 全身参照軌道をMuJoCoで再生する。
  ```bash
  cd SLIP_test/multi-body && /usr/bin/python3 play.py
  ```

- 全身参照軌道の配布用ZIPを更新する。
  ```bash
  /usr/bin/python3 SLIP_test/multi-body/package_trajectory.py
  ```
