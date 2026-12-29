# SLIPからトルク駆動の全身運動生成

SLIP軌道の全身トルク追従計算とMuJoCoでの物理積分は `torque.py` を使う。通常の生成では、TN制約付きQPの指令を脚・相別の `Motor/torque` に入れた `SLIP_base_traj.zip` と `../../src/reference/SLIP_base_traj.zip` も更新する。

- 全身運動を生成する。
  ```bash
  /usr/bin/python3 torque.py
  ```
- 生成した運動を再生する。
  ```bash
  /usr/bin/python3 torque.py play
  ```
- 加速区間と定常20歩を生成し、MuJoCoで初期状態から繰り返し物理積分する。
  ```bash
  /usr/bin/python3 torque.py physics
  ```
- ROS2と同じ指令保持で生成・物理積分する。
  ```bash
  /usr/bin/python3 torque.py --hold
  /usr/bin/python3 torque.py physics --hold
  ```
- 保存トルクの再積分結果を照合する。
  ```bash
  /usr/bin/python3 torque.py check
  ```

定常1周期の関節角、トルク、床反力、実機モデルのばね伸長は `plot_cycle.py` で描画する。
結果は `SLIP_base_traj/steady_cycle.png` に保存される。

```bash
/usr/bin/python3 plot_cycle.py
```

積分結果は `integrated/motion.npz`、`--hold` 指定時は `integrated/hold.npz` に保存する。
軌道の追従誤差やシミュレーション条件は `torque.py` の出力と配列を参照する。

`play` は保存済み運動をMatplotlibで描画する。物理積分は行わず、保存区間の後は最終1周期を前進量付きで繰り返す。`graph` は保存済みトルク、関節角、実機ばね伸長を表示し `integrated/motion_graph.png` に保存する。`--hold` 指定時の保存先は `integrated/hold_graph.png`。

`physics` は開始時に加速区間と定常10周期（左右各10歩、合計20歩）のトルクを生成し、`integrated/physics_20steps.npz` に保存する。`--hold` の保存先は `integrated/physics_hold_20steps.npz`。生成が完了してからMuJoCoビューアを開き、全トルク列を物理積分する。終端ではMuJoCoの位置、速度、時刻、PID積分値、指令履歴を初期化して同じ全区間を繰り返す。指令方式は各回を通して一定。ビューアを閉じるかCtrl+Cで終了する。
