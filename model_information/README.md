# MuJoCo standalone model

このフォルダ全体を別プロジェクトへコピーして使用します。

- `scene.xml`: 質量・慣性・接続・関節・閉ループ拘束・接触・床・初期姿勢を含むモデル。
- `meshes/`: XMLが参照する簡略化STLのみ。
- `simulate.py`: モーターTN制限と、XMLだけでは表せないばね予圧・ソフトリミットを適用する最小実行コード。
- `requirements.txt`: Python依存パッケージ。

```powershell
python -m pip install -r requirements.txt
python simulate.py
python simulate.py --headless --seconds 1
```

ROS2からは `Simulator` を生成し、`step(torque_nm)` に左股・左膝・右股・右膝の順で4つの関節側トルク [Nm] を渡します。1回で0.125 ms進みます。状態は `sim.data`、モデルは `sim.model` から取得できます。関節名は `left_hip`, `left_knee`, `right_hip`, `right_knee`。足首は受動関節です。ROS2の通信処理は移植先で接続してください。

世界座標はX前、Y左、Z上、SI単位です。モデル原点は胴体のCAD原点で、初期位置はXMLの `initial` キーフレームに記録しています。現在の機構は前後・上下移動とピッチ回転を許す矢状面拘束付きです。自由浮遊3D運動にする場合はXMLのルート関節を変更してください。

XMLだけを直接使用する場合も `initial` キーフレームを適用してください。ばね予圧・ソフトリミットとTN制限は `simulate.py` 相当の処理が必要です。線形ばね剛性はXMLに含まれます。

実行例の入力はゼロトルクです。走行制御器は含まれていないため、自立や走行を行うにはROS2側などから制御トルクを与えてください。
