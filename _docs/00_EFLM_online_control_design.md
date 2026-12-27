# EFLM二脚ロボットのオンライン制御構想

2026-12-27 時点の検討内容

## 1. 目的

オフライン最適化によって得られた自由軌道床反力と周期運動を実機で実現する．受動弾性の将来状態を考慮しながら床反力を追従・修正し，外乱に対して周期運動へ復帰する制御系を構築する．また，遊脚運動を着地準備だけでなく胴体回転の抑制にも利用する．

## 2. 全体構成

```mermaid
flowchart TD
    A[Offline trajectory optimization: ROM → Multi-body] --> B[Elastic Kinodynamic MPC]
    A --> C[Swing trajectory planner]
    B --> C
    B --> D[Multi-body WBC: inverse dynamics QP]
    C --> D
    D --> E[EFLM biped robot]
    E --> F[State and contact estimator]
    F --> B
    F --> C
    F --> D
```

| 階層 | 使用モデル | 役割 |
|---|---|---|
| Offline Optimization | ROM → Multi-body | 自由軌道床反力・周期運動の生成 |
| Elastic Kinodynamic MPC | 単質点＋EFLM幾何学＋受動弾性動力学 | 床反力の予測・追従・周期解への復帰 |
| Swing Planner | 受動バネ運動を無視した2自由度脚モデル | 着地準備・胴体回転抑制 |
| Multi-body WBC | 全身動力学 | 各目標を統合し4モータのトルクを決定 |

MPCは将来の運動を計画し，WBCは現在の全身状態において実現可能な入力を決定する．MPCとWBCは別の役割を持ち，WBCは単なる床反力からトルクへの変換器ではない．

## 3. オフライン軌道最適化

既存のMATLABによるROMおよびMulti-body最適化を利用する．参照データとして重心位置・速度，床反力，関節位置・速度，モータトルク，バネ状態，接触位相および着地・離地状態を保存する．主目的は高速な周期運動の生成であり，CoTも評価する．オンラインでは実際の接触イベントに応じた参照位相の更新を検討する．

## 4. Elastic Kinodynamic MPC

### 4.1 基本方針

通常の単質点MPCでは床反力を直接入力として扱うが，EFLMでは各脚の能動入力は2モータのみであり，ankleのバネは直接制御できない．したがって，バネ状態を初期状態として取り込み，モータ入力による将来の弾性状態と床反力の変化を予測する．

先行検討した並列弾性のKinodynamic MPCと同様に機構の運動学・入力制限を考慮するが，今回は受動弾性の時間発展も扱う．名称は暫定的にElastic Kinodynamic MPCとする．

### 4.2 状態・入力の候補

既存ROMの一般化座標を利用する案：

$$
\boldsymbol p=[x,z,q,l]^\mathsf T,\qquad
\boldsymbol X=[\boldsymbol p^\mathsf T,\dot{\boldsymbol p}^\mathsf T]^\mathsf T
$$

$$
\boldsymbol u=[\tau_1,\tau_2]^\mathsf T
$$

バネ変位 $ds=\mathcal S(\boldsymbol p)$ が幾何学的に決まる場合は独立状態として追加しない．8状態・2入力は暫定案であり，独立座標，アクチュエータ座標との対応，接触モデルを確認する．

$$
\boldsymbol X_{k+1}=\mathcal F(\boldsymbol X_k,\boldsymbol u_k),\qquad
\boldsymbol f_k=\mathcal H(\boldsymbol X_k,\boldsymbol u_k)
$$

### 4.3 目的関数の候補

$$
J=\sum_{k=0}^{N-1}\left(\|\boldsymbol f_k-\boldsymbol f_k^{ref}\|_{W_f}^2+\|\boldsymbol X_{G,k}-\boldsymbol X_{G,k}^{ref}\|_{W_G}^2+\|\boldsymbol u_k\|_{W_u}^2\right)+\|\boldsymbol X_N-\boldsymbol X_N^{ref}\|_{W_T}^2
$$

- 自由軌道床反力の形状を可能な限り維持する．
- 重心状態の誤差に応じて床反力を修正し，目標離地状態・周期状態への復帰を図る．
- モータトルク・速度，関節可動域，摩擦，片側接触，バネ変形等の制約を考慮する．

外力が床反力と重力のみの場合，目標離地速度に必要な残り力積は

$$
\boldsymbol I_{rem}^{cmd}=m(\boldsymbol v_{LO}^{ref}-\boldsymbol v_G)-m\boldsymbol g T_{rem}
$$

となる．ブーム等の外力がある場合はその力積も考慮する．離地状態への復帰だけで周期安定性が保証されるわけではなく，周期間の収束性を検証する．

### 4.4 WBCへの出力

目標床反力，予測重心状態，立脚モータトルク，立脚運動の予測系列を渡す．遊脚計画にも予測系列を利用する．

## 5. 遊脚運動計画

### 5.1 モデルの簡略化（決定方針）

遊脚中の受動バネ運動は無視する．遊脚を2自由度の剛体脚として扱い，MATLAB最適化で問題となっていた受動自由度の運動計画をオンラインでは行わない．ただし，実機でのバネ変形が十分小さいか，機械的に拘束されるかによって全身モデルでの扱いは異なる．

### 5.2 着地時刻と終端状態

実際の離地時刻と反対脚の立脚運動の予測から次の着地時刻を見積もり，残り遊脚時間 $T_{rem}=\hat t_{TD}-t$ に合わせて軌道を更新する．着地位置・関節姿勢・関節速度を次の立脚運動へ接続する．B-splineまたはBézier曲線を候補とする．

### 5.3 胴体回転抑制

立脚運動はなるべく変更せず，遊脚の慣性・反作用を利用して胴体回転を抑制する．MPCの立脚予測を利用して予測的に遊脚軌道を生成する．

$$
J_{sw}=w_{TD}\|\boldsymbol X_{sw}(t_{TD})-\boldsymbol X_{TD}^{ref}\|^2+\int_t^{t_{TD}}\left[w_B(\ddot\theta_b-\ddot\theta_b^{cmd})^2+w_\tau\|\boldsymbol\tau_{sw}\|^2\right]d\xi
$$

$$
\ddot\theta_b^{cmd}=\ddot\theta_b^{ref}+K_p(\theta_b^{ref}-\theta_b)+K_d(\dot\theta_b^{ref}-\dot\theta_b)
$$

全身重心周りの角運動量は $H_G=H_B+H_{st}+H_{sw}$ と分解できる．遊脚は主に角運動量の再配分を担い，外力モーメントなしに全身角運動量そのものを変更することはできない．着地準備と回転補償の両立可能性を検証する．

## 6. Multi-body WBC（逆動力学QP）

決定変数は一般化加速度，4モータのトルク，接触力とする．必要に応じて閉ループ拘束反力やスラック変数を追加する．

$$
M(\boldsymbol q)\ddot{\boldsymbol q}+\boldsymbol h=S^\mathsf T\boldsymbol\tau+J_c^\mathsf T\boldsymbol f_c+\boldsymbol Q_s
$$

ここで $\boldsymbol q$ は全身一般化座標であり，ROMのスカラー座標 $q$ とは区別する．受動バネ一般化力 $\boldsymbol Q_s$ はモデルから計算する．

目的関数の候補：

$$
J_{WBC}=w_f\|\boldsymbol f_c-\boldsymbol f_c^{MPC}\|^2+w_{st}\|\boldsymbol\tau_{st}-\boldsymbol\tau_{st}^{MPC}\|^2+w_{sw}\|\ddot{\boldsymbol q}_{sw}-\ddot{\boldsymbol q}_{sw}^{cmd}\|^2+w_B|\ddot\theta_b-\ddot\theta_b^{cmd}|^2+w_\tau\|\boldsymbol\tau\|^2
$$

主な制約：全身動力学，接触拘束 $J_c\ddot{\boldsymbol q}+\dot J_c\dot{\boldsymbol q}=0$（剛体接触を仮定する場合），摩擦 $|f_x|\leq\mu f_z$，$f_z\geq0$，モータ・関節制限，必要に応じた四節リンク閉ループ拘束．非接触脚の床反力はゼロとする．

立脚床反力を優先するWeighted QPまたはHQPを検討する．床反力と立脚トルクはモデル差によって同時に一致できない場合があるため，ソフトタスクとする．WBCによる入力補正がMPCの弾性状態予測を損なわないか確認する．オフラインの接触モデルとWBCの剛体接触近似の整合性も検討する．

## 7. 状態推定・接触判定

優先するのは接触状態の判定と全身重心位置・速度の推定である．

- エンコーダ・IMU・バネ変位を利用した接触判定（位相，閾値，ヒステリシス等を検討）．
- 立脚中は固定足先を基準とする運動学的状態推定とIMUの融合．
- 空中ではIMUや運動モデルによる予測．ブーム拘束があれば考慮する．
- 全リンクの質量分布から全身重心を計算する．

実床反力推定は初期制御系の必須要素としない．MPC・WBC内部の床反力は計画値であり，実測値とは異なる．研究上の床反力追従性能を評価するには別途測定または推定手段が必要である．

## 8. ROS 2 / Raspberry Pi 4 実装案

| 処理 | 初期目標 | 発展目標 |
|---|---:|---:|
| センサ取得・接触判定・状態推定 | 500 Hz | 1000 Hz |
| Multi-body WBC | 200 Hz | 500 Hz |
| Kinodynamic MPC | 50 Hz | 100 Hz |
| Swing Planner | 50 Hz | 100 Hz |
| モータ通信 | 500 Hz | 帯域測定後に決定 |

C++を中心とし，ROS 2 Jazzy / Ubuntu 24.04 ARM64を候補とする．Eigen・Pinocchio（動力学），ProxQPまたはOSQP（WBC），acados＋CasADi（MPC），ros2_control・SocketCAN（実機接続），MuJoCo（シミュレーション）を候補とする．四節リンクは独立座標化または閉ループ拘束の導入が必要．

4コアの割当案はOS・ログ，I/O・状態推定，WBC，MPC・遊脚計画とする．高速ループは同一プロセス内のデータ共有等を検討し，MPCの期限超過がWBCを停止させない構成とする．時刻付き参照，古い参照の無効化，求解失敗時の安全なフォールバックを設計する．

現在の1系統Classic CAN構成では，4台に各1指令・1応答，130 bit/frame，1 Mbpsと仮定すると500 Hzで約52%の帯域を使用する．1000 Hzでは約104%となるため，実際の通信仕様を確認する．制御周期・ライブラリ互換性・計算時間は未検証である．

## 9. 実装・評価の進め方（暫定）

1. MuJoCoと共通制御インターフェースの構築，全身動力学の検証．
2. 真値状態・接触情報を使用した逆動力学QPによる基準運動追従．
3. 接触判定・重心状態推定の導入と真値比較．
4. 遊脚時間調整・胴体回転補償の導入．
5. 単質点MPCを比較対象として構築し，弾性状態を考慮したKinodynamic MPCを導入．
6. Raspberry Pi 4で計算時間・ジッタ・CAN帯域を測定し，実機統合する．

評価指標：床反力追従誤差，周期状態への収束性，着地状態誤差，胴体姿勢偏差，平均走行速度，CoT，計算時間・期限超過率．遊脚補償と弾性予測の有無を比較し，各要素の効果を分離する．

## 10. 未確定事項

- MPCの独立状態・入力・接触モデル，予測区間，LTV-MPCとNMPCの選択．
- 離地・着地時刻の予測方法と周期復帰の終端条件．
- 遊脚最適化のパラメータ化と胴体回転補償の実現可能性．
- WBCのタスク優先順位・重み，ROMとの整合性，受動自由度の扱い．
- 状態推定器の詳細，実床反力の評価手段，ブームの力学的影響．
- Pi 4での実時間性能，通信仕様，安全停止・フォールバック．
- 先行研究との比較および制御手法としての新規性の確認．

本資料は現時点の会話に基づく設計構想であり，数式・周波数・ソフトウェア選定は特記した方針を除き暫定案である．実装や実験による検証は行っていない．
