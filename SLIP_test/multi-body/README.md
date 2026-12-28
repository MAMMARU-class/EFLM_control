# SLIPから全身参照軌道への写像

プロジェクト直下から次を実行する。ROSは不要。Viewerを閉じると終了する。

```bash
cd SLIP_test/multi-body
/usr/bin/python3 play.py
```

速度を半分にする場合は `--speed 0.5`。画面なしで始動と定常3周期の閉リンクを確認するには
`/usr/bin/python3 play.py --headless`。再計算は以下を実行する。

```bash
OPENBLAS_NUM_THREADS=1 /usr/bin/python3 mapping.py
```

この環境では .deps にMuJoCoを展開済み。別の環境では Python 3.10 で
`/usr/bin/python3 -m pip install --target .deps -r requirements.txt` を実行する。
入力は ../output/trajectory.npz と model/ 以下にコピーしたMJCFとSTL。
計算と再生のどちらも SLIP_test 内で完結する。

## 保存仕様

`SLIP_base_traj/startup` と `SLIP_base_traj/steady` に共通データの
`common.npz` と、左右それぞれの `left_stance.npz`、`left_swing.npz`、
`right_stance.npz`、`right_swing.npz` を保存する。
各相ファイルの `Timing/sample_index` で共通時間列と対応付ける。

配布用は `SLIP_base_traj.zip`。ROS2プロジェクトへ移動して展開し、制御器から利用する。
ZIPには軌道データ、`manifest.json`、`report.json`、`FORMAT.md` を含む。
仕様は `_docs/EFLM_reference_trajectory_design.md` と同梱の `FORMAT.md` を参照。
再梱包は `/usr/bin/python3 package_trajectory.py` で実行する。

## 計算と制約

元の8秒のうち左着地前の飛行区間から次の同位相までを切り出す。
初期接地を除く26回の着地後、5.556秒から左右1周期を繰り返す。
飛行中の両端を5次重みで補間して前進変位以外の姿勢を接続する。
定常区間は周期化した参照で、SLIPの自然収束を判定したものではない。

胴体を水平に保ち、足先と全身重心を逆運動学で合わせる。
四節リンクの閉拘束反力を仮想仕事で消去し、受動座標の力残差からばね変位を反復補正する。
接触中は摩擦係数0.4の摩擦円錐内で、並進力残差の二乗和と
ピッチ反力トルクの二乗の25倍を最小化するQPを非負最小二乗で解く。
report.json の比較対象はピッチ項の重みゼロ。飛行中は床反力ゼロ。

Viewerは保存姿勢を順に設定して順運動学を描画する。
トルクは逆動力学の要求値で、モータ飽和、速度制限、乾性摩擦を含む追従制御は別途必要。
床反力と受動軸の力に残差があり、トルクのみで同じ運動を再現できる保証はない。
