# EFLM 共通参照軌道の保存仕様

上位計画器が生成した参照をMPCやWBCなどの制御器へ渡すための形式を定める。
現在のSLIPからの全身写像出力は形式バージョン2を使用する。

## 配布とディレクトリ

生成先は `SLIP_test/multi-body/SLIP_base_traj/`。
配布ファイルはその隣の `SLIP_base_traj.zip`。展開すると以下の構成になる。
ROS2プロジェクトへZIPを移動して展開し、制御器から参照する。
データの読み込みにROS2やMuJoCoは必要ない。

```text
SLIP_base_traj/
├── manifest.json
├── FORMAT.md
├── report.json
├── startup/
│   ├── common.npz
│   ├── left_stance.npz
│   ├── left_swing.npz
│   ├── right_stance.npz
│   └── right_swing.npz
└── steady/
    ├── common.npz
    ├── left_stance.npz
    ├── left_swing.npz
    ├── right_stance.npz
    └── right_swing.npz
```

`startup` は始動から定常接続直前まで、`steady` は繰り返す左右1周期。
`stance` は接地予定がtrue、`swing` はfalseのサンプルを収録する。
各相ファイルには同じ相の複数の区間が時刻順に入る。

`.npz` はNumPyの圧縮アーカイブで、内部はキーごとの `.npy` 配列。
キーの `/` は階層を表す文字で、ディレクトリではない。
Pythonでは `np.load(path, allow_pickle=False)` で読み込む。
C++の利用側にはNPZ/NPY対応の読み込み処理が必要。
数値はfloat64、接触はbool、サンプル番号はint64。オブジェクト配列を使用しない。
JSONはUTF-8のメタデータ・計算結果、MDはUTF-8の仕様書。

## 共通データ

`common.npz` の時間方向の長さをNとする。単位はSI、矢状面の並進は前方x・上方zの順。
左右はleft・rightの順。標本周期は0.002 s、各区間のローカル時刻は0から始まり終端を含まない。

| キー | 形状 | 意味 |
|---|---|---|
| Timing/time | N | 区間内時刻、s |
| Timing/contact_schedule | N×2 | 左右の接地予定 |
| Timing/stance_duration | N×2 | 所属する立脚区間の継続時間、s。遊脚中は0 |
| Timing/swing_duration | N×2 | 所属する遊脚区間の継続時間、s。立脚中は0 |
| Body/position, velocity, acceleration | 各N×2 | 胴体基準点の世界座標運動、m、m/s、m/s² |
| CoM/position, velocity, acceleration | 各N×2 | 全身重心の世界座標運動、m、m/s、m/s² |
| Metadata/target_velocity | スカラー | 始動ではSLIP設定値1 m/s、定常では周期平均速度 |
| Metadata/cycle_duration | スカラー | 定常の周期時間、s。始動では区間長 |
| Metadata/stride_length | スカラー | 定常の周期前進量、m。始動では区間移動量 |
| Diagnostics/balance_residual | N×5 | 前後力N、鉛直力N、ピッチ反力Nm、左・右ばね座標の力残差N |

相の継続時間は保存データで観測できる区間長。始動の端にかかる相は切り詰められる場合がある。
定常は前後に周期を接続して相の継続時間を計算する。
胴体角度は水平固定のため配列を持たない。

## 脚・相ごとのデータ

各脚の立脚・遊脚ファイルの行数をMとする。
`Timing/sample_index` は `common.npz` の行番号（0始まり）。
`Timing/time` は共通の時刻列をその番号で選んだもの。相の開始を0にはしない。
番号が連続する範囲が1つの相区間を表す。離れた区間の間を補間しない。
同じ脚の立脚と遊脚の番号は重複せず、合わせると0からN−1を覆う。

以下の `Leg` は左なら `LeftLeg`、右なら `RightLeg` に置き換える。

| キー | 形状 | 意味 |
|---|---|---|
| Timing/sample_index | M | 共通時間列の行番号 |
| Timing/time | M | 区間内時刻、s |
| Leg/Joint/position, velocity, acceleration | 各M×3 | Hip・Knee・受動Ankle、rad、rad/s、rad/s² |
| Leg/Motor/torque | M×2 | 配布ZIPではTN制約付きQPのHip・Knee出力軸指令、Nm。生成元の展開ディレクトリでは写像時の要求トルク |
| Leg/Spring/displacement | M | 伸長変位ds、m |
| Leg/Spring/velocity | M | dsの時間微分、m/s |
| Leg/Spring/force | M | 復元力、N。伸長に抗する方向が負。予圧・粘性を含む |
| Leg/Foot/position, velocity, acceleration | 各M×2 | 世界座標の足先運動、m、m/s、m/s² |
| Leg/GroundReactionForce/Fx, Fz | 各M | 地面から機体へ作用する床反力、N |
| Leg/Playback/pivot | M | MuJoCo再生に用いる従属関節角、rad |

関節角は同梱生成コードのMJCFのqpos規約に従う。足先はサイトYのパッド中心で、
接地高さは床上0.0125 m。微分値は相ごとに再計算せず、分割前の連続軌道から求める。

## 接続と繰り返し

始動を一度読み、定常を繰り返す。両区間の位置は同じ世界座標で保存される。
定常のk周目（k=0,1,…）は、Body・CoM・Footのx位置へ
`k * Metadata/stride_length` を加える。速度・加速度・関節角・力はそのまま使う。
定常の時刻には始動時間とk周期分を加える。
周期の境界で分かれた相区間は接触予定を使って前後周期を接続する。

`manifest.json` はバージョン、標本周期、座標順序、区間名、相名を持つ。
`report.json` は区間ごとの誤差・反力・要求トルク等の計算結果を持つ。
現在の定常参照は飛行区間で周期接続した軌道。
生成元の要求トルクがモータ上限を超える箇所と動力学残差があるため、利用する制御器で実現可能性を考慮する。配布ZIPの `Motor/torque` はMuJoCo積分中のQP指令をTN制約後に保存した値。実際の各積分ステップで適用した値は `integrated/motion.npz` の `applied` に保存する。

## 生成と読み込み

`SLIP_test/multi-body` で `/usr/bin/python3 torque.py` を実行すると、TN制約付きトルク軌道を計算し、同ディレクトリの `SLIP_base_traj.zip` とプロジェクトの `src/reference/SLIP_base_traj.zip` を更新する。

```python
import numpy as np
with np.load('SLIP_base_traj/steady/left_stance.npz', allow_pickle=False) as leg:
    indices = leg['Timing/sample_index']
    torque = leg['LeftLeg/Motor/torque']
```
