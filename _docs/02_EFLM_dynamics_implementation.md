# 02_EFLM Biped 全身運動学・動力学計算基盤の構築

## 1. 目的と対象範囲

ROS 2–MuJoCoシミュレーション環境の構築完了を前提とし、接触判定・状態推定、Multi-body WBC（逆動力学QP）、遊脚運動生成およびElastic Kinodynamic MPCで共通利用する全身力学計算ライブラリを構築する。

本段階では制御則、MPC、QPソルバ、状態推定器は実装しない。シミュレータの真値を検証用入力として利用するが、制御用ライブラリはシミュレータの内部状態に依存させない。

## 2. 開発環境と基本方針

- Ubuntu 22.04 LTS / ROS 2 Humble
- C++17、ament_cmake、colcon、Eigen
- 力学計算バックエンド：MuJoCo C API（暫定採用）
- 機体モデル：既存MJCFおよびSTL
- 実機計算機：Raspberry Pi 4（ARM64）
- 駆動モータ：CubeMars AK60-6 V1.1 KV80 ×4
- モータ仕様参照先：`/home/hibiki/UEC/lab/EFLM_control/_docs/cuvemars_robotic_motor_solution.pdf`

モータ反射慣性、伝達比、摩擦、弾性要素は既存MJCFの設定を確認し、二重計上しない。モータ仕様PDFの数値は実装時に確認する。

## 3. パッケージ作成

ワークスペースのルートを `/home/hibiki/UEC/lab/EFLM_control` とする。

```bash
source /opt/ros/humble/setup.bash
cd /home/hibiki/UEC/lab/EFLM_control/src
ros2 pkg create eflm_dynamics --build-type ament_cmake
cd eflm_dynamics
mkdir -p include/eflm_dynamics src test config
sudo apt install libeigen3-dev
```

```text
EFLM_control/
├── _docs/
├── launch/
└── src/
    ├── eflm_description/
    ├── eflm_simulation/
    └── eflm_dynamics/
        ├── CMakeLists.txt
        ├── package.xml
        ├── include/eflm_dynamics/
        │   ├── robot_model.hpp
        │   ├── kinematics.hpp
        │   ├── dynamics.hpp
        │   └── elasticity.hpp
        ├── src/
        │   ├── robot_model.cpp
        │   ├── kinematics.cpp
        │   ├── dynamics.cpp
        │   └── elasticity.cpp
        ├── config/model_mapping.yaml
        └── test/
```

既存のeflm_simulationで使用しているMuJoCoのバージョンとCMakeリンク方法を再利用する。CMakeではEigen3とMuJoCoをリンクした共有ライブラリを作成し、ヘッダ・ライブラリ・CMakeターゲットをinstall/exportする。MuJoCoのCMakeターゲット名は既存環境で確認する。ROS通信はライブラリ本体に含めない。

## 4. Stage 2-1：モデル読み込みと座標定義

1. 既存MJCFのjoint、body、site、actuator、equality、spring、armatureを確認する。
2. `mj_loadXML` と `mj_makeData` により制御用の独立したモデル・データを生成する。シミュレータのmjDataは共有しない。
3. `nq`、`nv`、`nu`、各関節のqpos/dofアドレスを取得する。IDは名前から解決する。
4. 胴体、左右の駆動関節、受動関節、四節リンク従属関節、ブーム拘束の有無を整理する。
5. ROS座標系、関節符号、原点、モータ出力軸と関節の対応をmodel_mapping.yamlに記述する。
6. 外部入力としてqposとqvelを受け取り、モデル状態を更新するAPIを作成する。free jointがある場合はクォータニオンを正規化し、nqとnvを区別する。

完了条件：任意の有効な状態を入力でき、シミュレータと制御用モデルのリンク姿勢が一致する。

## 5. Stage 2-2：運動学

| 計算対象 | MuJoCo API・実装方法 |
|---|---|
| 足先位置・姿勢 | site_xpos、site_xmat |
| 足先ヤコビアン | mj_jacSite |
| リンクヤコビアン | mj_jacBody |
| 全身重心位置 | 対象機体の質量加重平均、またはsubtree_com |
| 重心ヤコビアン | mj_jacSubtreeCom、または質量加重平均 |
| 足先・重心速度 | J(q) v |
| ヤコビアン微分項 | 利用可能なAPIまたは方向微分による検証済み実装 |
| 重心角運動量行列 | mj_angmomMat（対象部分木を確認） |

状態更新後に `mj_forward` 等の必要な計算を実行する。足先siteが未定義ならMJCFに追加する。重心の対象にブームを含めるかは、制御モデルの系境界と一致させる。

ヤコビアン微分項は、初期実装では `mj_integratePos` により速度方向へ微小変位させ、中央差分でJの方向微分を求めてもよい。検証用の別mjDataを利用し、元の状態を変更しない。

完了条件：足先・重心位置と速度がMuJoCo真値および有限差分と一致する。

## 6. Stage 2-3：全身動力学

冗長座標を用いる場合の運動方程式を以下とする。

$$
M(q)\dot v+h(q,v)=B(q)\tau+J_c^Tf_c+Q_s+Q_d+J_\phi^T\lambda_\phi+Q_{ext}
$$

- M：質量行列
- h：重力・コリオリ・遠心力項
- B：モータ出力軸トルクから一般化力への写像
- J_c：接触ヤコビアン
- Q_s、Q_d：弾性力、減衰等の受動力
- J_phi、lambda_phi：閉リンク拘束と拘束反力
- Q_ext：必要に応じてブーム等の外力

| 計算対象 | 実装方法 |
|---|---|
| M | mj_fullMでqMを展開 |
| h | qfrc_bias |
| 受動力 | qfrc_passiveを確認し、弾性・減衰等の内訳を整理 |
| B | actuator_momentとアクチュエータの伝達・力の定義から構築 |
| 逆動力学検証 | mj_inverse、または運動方程式の残差評価 |

MuJoCoの配列をEigenへ変換する際は行優先の格納順序に注意する。接触力・拘束力・受動力を非線形項に混入させない。mj_inverseの結果は拘束や受動力を含む定義を確認して比較する。

完了条件：質量行列が対称正定値であり、同じ状態・加速度・外力条件で運動方程式の残差が十分小さい。

## 7. Stage 2-4：閉リンク拘束と弾性機構

四節リンクの閉リンク拘束を明示的に整理する。

$$
\phi(q)=0,\quad J_\phi v=0,\quad J_\phi\dot v+\dot J_\phi v=0
$$

- 冗長座標方式：拘束ヤコビアンと拘束反力を後段のWBCで扱う。
- 独立座標方式：従属関節を消去し、縮約された質量行列・一般化力を構成する。

初期段階では既存MJCFに合わせた冗長座標方式を候補とする。MuJoCoの接触・equality等の拘束行を混同しないよう、拘束種別とIDを確認する。ソフト拘束のシミュレーションとWBCの理想拘束との差を検証する。

バネ変位をdsとし、線形バネの場合は以下を基本とする。

$$
U_s=\tfrac12 k_s ds(q)^2,\qquad Q_s=-k_s ds(q)J_{ds}^T
$$

ここでJ_dsは一般化速度に対するバネ変位速度のヤコビアンである。実際のバネ形状、自然長、プリロード、非線形性は既存MJCFおよびMATLABモデルに従う。遊脚中の受動バネ運動を無視する制御上の近似は後段で導入し、本段階では物理モデルの受動自由度を勝手に削除しない。

完了条件：閉リンク拘束残差と弾性力が既存モデルと整合する。

## 8. Stage 2-5：ライブラリAPIの整備

以下はAPIの設計例であり、実際の座標数・関節名は既存モデルに合わせる。

```cpp
model.setState(qpos, qvel);
model.update();
model.massMatrix();
model.biasForce();
model.passiveForce();
model.actuationMatrix();
model.footPosition(leg);
model.footJacobian(leg);
model.footJacobianDotV(leg);
model.comPosition();
model.comVelocity();
model.comJacobian();
model.angularMomentumMatrix();
model.springDisplacement(leg);
model.springGeneralizedForce();
model.closureJacobian();
model.closureJacobianDotV();
```

単位はSI、座標系は原則worldとする。各APIの出力座標系、次元、符号を明記する。状態更新と各計算を分離し、同一状態に対する重複計算を避ける。

## 9. Stage 2-6：数値検証

テストはament_cmake_gtest等を用いて自動化する。

| テスト | 確認内容 |
|---|---|
| モデル読み込み | 名前解決、次元、質量、慣性、関節範囲 |
| 順運動学 | 同一姿勢での足先・重心位置 |
| ヤコビアン | 有限差分との比較 |
| 速度 | Jvと真値の比較 |
| 加速度 | J dv + dJ vの比較 |
| 質量行列 | 対称性・正定値性 |
| 動力学 | 運動方程式残差 |
| 弾性力 | ポテンシャルエネルギーの数値微分との比較 |
| 閉リンク | 位置・速度・加速度拘束残差 |
| MATLAB比較 | 同一座標・質量・外力条件での結果比較 |

静止姿勢、複数の有効な姿勢、立脚、遊脚、バネ変形状態を対象とする。MATLABとMuJoCoの座標や拘束方式が異なる場合は変換してから比較する。許容誤差は単位・モデルスケール・数値差分精度に応じて設定し、比較結果とともに記録する。

## 10. ビルドとテスト

```bash
cd /home/hibiki/UEC/lab/EFLM_control
source /opt/ros/humble/setup.bash
colcon build --symlink-install --packages-up-to eflm_dynamics
source install/setup.bash
colcon test --packages-select eflm_dynamics
colcon test-result --verbose
```

## 11. Stage 2-7：計算時間評価

Releaseビルドでx86_64開発PCとRaspberry Pi 4の両方を評価する。

```bash
colcon build --symlink-install --packages-up-to eflm_dynamics --cmake-args -DCMAKE_BUILD_TYPE=Release
```

- 状態更新、運動学、動力学、拘束計算および全処理の時間を測定する。
- ウォームアップ後に多数回実行し、平均、中央値、95/99パーセンタイル、最大値を記録する。
- 500 Hz WBCの全処理予算は2 msである。力学計算だけで予算を使い切らないことを確認する。
- 動的メモリ確保、モデル再読み込み、不要な接触計算を削減する。
- 性能が不足する場合はPinocchioや独立座標モデル、既存MATLABモデルのC++化を比較する。

## 12. 完了条件

- [ ] 独立した制御用モデルを読み込める。
- [ ] 一般化座標・速度、モータ、関節の対応が定義されている。
- [ ] 足先・重心の位置、速度、ヤコビアンを取得できる。
- [ ] 質量行列、非線形項、受動力、駆動写像を取得できる。
- [ ] 閉リンク拘束とバネ変位・弾性力を扱える。
- [ ] MuJoCo真値およびMATLABモデルとの比較結果が記録されている。
- [ ] 自動テストが通る。
- [ ] Raspberry Pi 4で計算時間を評価し、バックエンドの採否を判断できる。

## 13. 次段階

本段階の完了後、接触判定と状態推定を構築する。まず真値を入力とした逆動力学QPの単体検証を並行して進めてもよい。最終的には推定状態を用いたWBCへ移行し、オフライン軌道追従、遊脚運動生成、Elastic Kinodynamic MPCを順次追加する。

## 14. 未確定事項

既存MJCF、CMake設定、MATLABコード、モータ仕様PDFの実ファイルは本手順作成時には確認していない。したがって、関節数・座標構成、ブームの扱い、MuJoCoのバージョン、閉リンクの縮約方式、具体的なモータ定数、計算時間は未確定である。MuJoCo APIの採用と500 HzのWBCは設計候補・目標値であり、実測により確定する。
