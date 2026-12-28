# EFLM 共通参照軌道（ReferenceTrajectory）設計

## 1. 目的

複数の制御器から生成される参照運動の形式を固定し、提案する中間制御に与える上位命令を交換可能にする。
plannerとしては現在、オフライン最適化とSLIPを想定している。

制御は基本的に以下の3層とする。
- 上位層：理想的な周期運動の生成。
- MPC：立脚運動について、現在の受動弾性状態から将来の運動を予測し、実現可能な運動へ修正する。
- WBC：全身動力学と接触拘束を考慮して、立脚・遊脚のモータトルクを生成する。

胴体回転は固定する。制御用動力学モデルはMuJoCo非依存とし、MATLABの解析モデルをC++へ移植する方針とする。

## 2. データ構造

```text
ReferenceTrajectory
│
├── Timing
│   ├── time
│   ├── stance_duration
│   ├── swing_duration
│   └── contact_schedule
│
├── Body
│   ├── position
│   ├── velocity
│   └── acceleration
│
├── CoM
│   ├── position
│   ├── velocity
│   └── acceleration
│
├── LeftLeg / RightLeg
│   ├── Joint
│   │   ├── position
│   │   ├── velocity
│   │   └── acceleration
│   ├── Motor
│   │   └── torque
│   ├── Spring
│   │   ├── displacement
│   │   ├── velocity
│   │   └── force
│   ├── Foot
│   │   ├── position
│   │   ├── velocity
│   │   └── acceleration
│   └── GroundReactionForce
│       ├── Fx
│       └── Fz
│
└── Metadata
    ├── target_velocity
    ├── cycle_duration
    └── stride_length
```

## 3. 各データの定義

平面運動を対象とし、並進ベクトルは水平 x・鉛直 z の2成分とする。単位はSI単位系を使用する。

| 分類 | フィールド | 内容 | 単位・次元 |
|---|---|---|---|
| Timing | time | 参照軌道の時刻列 | s |
| Timing | stance_duration | 各脚の立脚時間 | s |
| Timing | swing_duration | 各脚の遊脚時間 | s |
| Timing | contact_schedule | 左右脚の接触予定 | bool × 2 |
| Body | position / velocity / acceleration | 胴体基準点の並進運動 | m / m/s / m/s²、各2成分 |
| CoM | position / velocity / acceleration | 全身重心の並進運動 | m / m/s / m/s²、各2成分 |
| Joint | position / velocity / acceleration | Hip・Knee・Ankle（受動）の関節運動 | rad / rad/s / rad/s²、各3成分/脚 |
| Motor | torque | Hip・Kneeの出力軸トルク | N·m、2成分/脚 |
| Spring | displacement | バネ変位 ds | m |
| Spring | velocity | バネ変形速度 | m/s |
| Spring | force | バネ反力（符号規約を統一） | N |
| Foot | position / velocity / acceleration | 足先の並進運動 | m / m/s / m/s²、各2成分/脚 |
| GroundReactionForce | Fx / Fz | 地面から機体に作用する床反力 | N、2成分/脚 |
| Metadata | target_velocity | 目標平均前進速度 | m/s |
| Metadata | cycle_duration | 左右脚が元の役割に戻る一周期の時間 | s |
| Metadata | stride_length | 一周期の前進変位 | m |

Bodyの情報は保持するが、基本的には与えられたCoM運動を全体重心が追従することが目的となる。
