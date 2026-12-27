# AK60-6 V1.1 KV80

出典は _docs/cuvemars_robotic_motor_solution.pdf の PDF 7 ページ（誌面 05）。
PRODUCT DRAWING の外形は径79 × 39.5 mm。ELECTRIC PARAMETERS の質量368 g は
MJCF 股モータの367.986 gと整合する。膝側はリンク質量に含まれると仮定し加算しない。

SPECIFICATIONS の減速比6対1、Back drive 0.2 Nm を使用。
後者は frictionloss の初期近似。粘性は既存の0.03 Nm s/radを維持。
ELECTRIC PARAMETERS の Inertia 243.5 g cm² は基準軸が明記されていない。
ロータ側と仮定し、出力側 armature に 0.0008766 kg m² を設定。
出力側の値と判明した場合は換算を見直す。

定格24 V、3 Nm、233 rpm、3.8 ADC。ピーク9 Nm、13.1 ADC。
Kt 0.135 Nm/A。ANALYTICAL GRAPH OF MOTOR OPERATION (24 VDC) の
Current は約3 Nmで約3.5 A、9 Nmで約13 A。電流・熱応答は未実装。
連続定格での試験には limits_nm を各3に設定する。ピーク持続時間は未確認。

同図の Speed 曲線を目視で読み、出力軸の rpm と Nm の対応を YAML に近似。
無負荷約285 rpm以上は駆動力ゼロ。低速は9 Nmまで、逆転方向は対称とする。
制動・回生の曲線は未確認のため逆向きの指令は速度によらず最大9 Nm。
gear は1で、指令・発生トルクとも減速後。MJCFの絶対上限も±9 Nm。
