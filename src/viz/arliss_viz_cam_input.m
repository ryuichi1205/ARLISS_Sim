function in = arliss_viz_cam_input(in, camMode, x0, h0)
%ARLISS_VIZ_CAM_INPUT 3D 画面の視点の設定を、実行の条件に入れる（モデルは書き換えない）
%  camMode：0 = 機体を追いかける（既定。モデルのまま）
%           1 = 自由。開始点のそばから始める（降下を計算するときは空の開始点、そうでなければ着地点）
%           2 = 自由。ゴールのコーンのそばから始める
%           自由のときは、画面の視点を CamRig から外す。マウスと W・A・S・D キーなどで動かせる。機体は追わない
%  x0     ：開始時の機体の状態 [東 北 …]（ゴールが原点）
%  h0     ：開始の高さ [m]（降下を計算するとき。0 なら地面の上）
if camMode ~= 1 && camMode ~= 2, return; end
V = arliss_viz_params();
p = [0 0 0];                                             % 見る相手（3D の世界の座標：x = 東、y = 北、z = 上）
if camMode == 1, p = [x0(1) x0(2) h0]; end
p(3) = p(3) + arliss_viz_height(p(1), p(2));
sc = [in.ModelName '/Viz/On/Scene Configuration'];
in = in.setBlockParameter(sc, 'vehTag', 'Custom');
c = p + V.freeCam; c(2) = -c(2);                          % 画面の視点の座標は y の向きが逆（右が正）。実際に動かして確かめた
in = in.setBlockParameter(sc, 'FreeCameraInitialTranslation', mat2str(c, 8));
in = in.setBlockParameter(sc, 'FreeCameraInitialRotation', mat2str(V.freeCamRot));
end
