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

startup と steady にそれぞれ common.npz、left.npz、right.npz を保存する。
各ファイルのキーは ReferenceTrajectory の階層を / で区切る。
例は `np.load("steady/left.npz")["LeftLeg/Motor/torque"]`。
common に Timing、Body、CoM、Metadata、両脚ファイルに各脚の全項目を格納。
軸は x 前方、z 上方。単位は SI。各区間はローカル時刻、2 ms標本、終端を含まない。
位置は共通の世界座標。Footはパッド中心Yで、床面より半径12.5 mm上に接地する。
接触予定と各相の時間は時刻×左右。該当相以外の時間は0。
始動の cycle_duration と stride_length は始動区間長と移動量に読み替える。
始動の target_velocity は元のSLIP設定値、定常は選択した周期平均。
ばね力は伸長に対する復元力を負とし、予圧と粘性を含む。
Playback/pivot は再生用の従属関節。Diagnostics/balance_residual は
前後力、鉛直力、ピッチ反力トルク、左右のばね座標の力残差。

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
