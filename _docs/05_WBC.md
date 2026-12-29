# Whole-body control

whole body control (WBC) を実装してみた．
非常に単純なものを入れたところ，position pd (従来の方法) ではムーンウォークし始めた．
とはいえ別に WBC もうまくいっているわけではない．

## WBCの概要

今回構築するWBCはQPベースで計算が進められ，4関節のトルクを出力とする．
まず，全身の運動方程式は次のように表される．

$$
\bm{M}(\bm{q}) \ddot{\bm{q}} + \bm{h}(\bm{q}, \dot{\bm{q}}) = \bm{S}^T \bm{\tau} + \bm{J}_c^T \bm{F}_c + \bm{Q}_s
$$

ただし，$\bm{M}$ は慣性行列，$\bm{h}$ は重力・コリオリ力，
$\bm{S}$ は能動関節の選択行列，$\bm{\tau}$ は関節トルク，
$\bm{J}_c$ は接触点のヤコビアン，$\bm{F}_c$ は接触点の反力，$\bm{Q}_s$ はバネによる一般化力である．

予圧を考慮し，バネの弾性力は次のように計算する．MuJoCoモデルで用いていたソフトリミットなどは考慮しない．

$$
F_{s,i} =
\begin{cases}
  0 & ds_i = 0 \\
  F_{pre,i} + k_s ds_i & ds_i > 0
\end{cases}
$$

であり，バネによる一般化力は，

$$
\bm{Q}_s = -\bm{J}_s^T \bm{F}_s
$$

ただし，$\bm{J}_s = \partial \bm{ds} / \partial \bm{q}$ である．

2脚の場合の一般化座標を

$$
\bm{q} =
\begin{bmatrix}
  x & z & \phi & q_{l,h} & q_{l,k} & q_{l,a} & q_{r,h} & q_{r,k} & q_{r,a}
\end{bmatrix}^{T}
$$

と定義した．
ただし，$\phi$ は胴体の回転角であり，簡単のため固定しているため基本は $\phi = \dot{\phi} = 0$ である．
ただ，実装ではIMUからの情報を直接入れる．
のちの計算でこの加速度を0にするコストが与えられる．

このとき，モータトルクは次のように表される．

$$
\bm{\tau} =
\begin{bmatrix}
  \tau_{l,h} & \tau_{l,k} & \tau_{r,h} & \tau_{r,k}
\end{bmatrix}^{T}
$$

運動方程式を一般化加速度について解くと，

$$
\ddot{\bm{q}} = \bm{M}^{-1}(\bm{q}) \left( -\bm{h}(\bm{q}, \dot{\bm{q}}) + \bm{S}^T \bm{\tau} + \bm{J}_c^T \bm{F}_c - \bm{J}_s^T \bm{F}_s \right)
$$

本研究のWBCでは，QPの決定変数を，

$$
\bm{y} = \begin{bmatrix} \bm{\tau} \\ \bm{F}_c \end{bmatrix}
$$

として計算を行う．
現在状態 $\bm{q}, \dot{\bm{q}}$ は既知であるため，

$$
\begin{aligned}
  \bm{A}_r &= \bm{M}^{-1}\bm{S}^T \\
  \bm{A}_F &= \bm{M}^{-1}\bm{J}_c^T \\
  \bm{b} &= -\bm{M}^{-1}(\bm{h} + \bm{J}_s^T \bm{F}_s)
\end{aligned}
$$

と定義すれば，

$$
\ddot{\bm{q}} =
\begin{bmatrix}
  \bm{A}_r & \bm{A}_F
\end{bmatrix}
\bm{y} + \bm{b}
$$

となるため，QPを構築することができる．

## 拘束条件

- **接触拘束**

  足先と地面を拘束する [@Time-Varying_Model_Predictive_Control_for_Highly_Dynamic_Motions_of_Quadrupedal_Robots]．

  $$
  \dot{\bm{p}}_c = \bm{J}_c \dot{\bm{q}} = 0
  $$

  時間微分すると，

  $$
  \bm{J}_c \ddot{\bm{q}} + \dot{\bm{J}}_c \dot{\bm{q}} = 0
  $$

- **摩擦制約**
- **モータTN特性**

## 目的関数

今回構築するWBCでは，2種類の走行フェーズを定義する．

- **立脚期**

  立脚は床反力を追従することを，遊脚は拘束モーメントを最小化することを主目的とする．
  遊脚には足先軌道追従をサブ目的として与える．

- **跳躍期**

  次に立脚となる側の遊脚は足先軌道追従を，もう片方の足は拘束モーメントの最小化を主目的とする．
  立脚とならない遊脚にも軌道追従をサブ目的として与える．

実際には次のような式で表される．

- **床反力追従**

  $$
  J_{Fc,i} = \|\bm{F}_{c,i} - \bm{F}^{ref}_{c,i}\|^2
  $$

- **足先軌道追従**

  足先加速度目標を

  $$
  \ddot{\bm{p}}_i^{cmd} = \ddot{\bm{p}}_i^{ref} + K_p(\bm{p}_i^{ref} - \bm{p}_i) + K_d(\dot{\bm{p}}_i^{ref} - \dot{\bm{p}}_i)
  $$

  として [@Stable_Rapid_Sagittal_Walking_Control_for_Bipedal_Robot_Using_Passive_Tendon]，目的関数を次のように設定する．

  $$
  J_{p,i} = \|\ddot{\bm{p}}_i - \ddot{\bm{p}}_i^{cmd}\|^2
  $$

- **胴体回転抑制**

  オフラインでの運動生成では，胴体の回転を拘束するために必要となる拘束モーメントを最小化していた．
  これに対し，本WBCでは胴体回転自由度を考慮した運動方程式を用いるため，胴体の角加速度を直接評価する．
  胴体の目標角加速度を

  $$
  \ddot{\phi}^{cmd} = -K_{p,\phi}\phi - K_{d,\phi}\dot{\phi}
  $$

  として，目的関数を次のように設定する．

  $$
  J_{\phi} = \left(\ddot{\phi} - \ddot{\phi}^{cmd}\right)^2
  $$

ここで，各走行フェーズにおいて主運動脚 $i_p$ と補償脚 $i_c$ を定義する．
立脚期では立脚脚を主運動脚，遊脚を補償脚とし，跳躍期では次に立脚となる遊脚を主運動脚，もう一方の遊脚を補償脚とする．

立脚期の目的関数を

$$
J_{st} = w_{Fc} J_{Fc,i_p} + w_{\phi} J_{\phi} + w_{p,sub} J_{p,i_c}
$$

とする．また，跳躍期の目的関数を

$$
J_{fl} = w_{p,main} J_{p,i_p} + w_{\phi} J_{\phi} + w_{p,sub} J_{p,i_c}
$$

とする．

主運動脚の運動追従に対して大きな重みを与え，補償脚の足先軌道追従に対しては小さな重みを与える．
これにより，主運動脚の運動を可能な限り維持しながら，補償脚の運動を優先的に変化させることで胴体の回転を抑制する．

各目的関数は決定変数 $\bm{y}$ の二次関数として表されるため，線形の等式・不等式制約の下でQPとして解くことができる．
