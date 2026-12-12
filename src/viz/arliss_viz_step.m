function u = arliss_viz_step(tv, xd, x0, phase, goalState, camLog, todStartH, gnss, flt, flightMode)
%ARLISS_VIZ_STEP 3D 表示の 1 コマぶん。Simulink の Viz サブシステムから 0.1 s ごとに呼ばれる
%  tv        ：シミュレーションの時刻 [s]
%  xd        ：tPre 秒前の機体の状態（5 個）。phase, goalState, camLog（赤%, coneX, aec, 接触）も tPre 秒前のもの
%  x0        ：着地点の状態（X0）
%  todStartH ：開始時刻（現地時 [h]）。カメラ画像の太陽の位置に使う
%  gnss      ：tPre 秒前の GNSS の測位値 [lat lng]（地図に描く。省略可）
%  flt, flightMode：段階⑥。flt = [高さ nichrome1On nichrome2On]。flightMode >= 1 のとき、演出ではなく計算どおりに描く
%                   （このとき xd などは遅らせていない今の値）
%  u         ：1×51。arliss_viz_layout の順に、各アクターの位置・向き・拡大率
%  状態（タイヤの角度・視点の向き・窓）は persistent に持つ。tv = 0 でやり直す
persistent S A V hud
if isempty(A), A = arliss_viz_assets(); V = arliss_viz_params(); end
if nargin < 8, gnss = [0 0]; end
if nargin < 10, flightMode = 0; end
F = [];
if flightMode >= 1, F = struct('h', flt(1), 'n1', flt(2), 'n2', flt(3), 'phase', phase); end
if tv <= 0 || isempty(S), S = []; if isstruct(hud) && isfield(hud, 'fig') && isgraphics(hud.fig), close(hud.fig); end, hud = []; end
[o, S] = arliss_viz_pose(tv, xd(:)', x0(:)', S, A, V, F);
u = [o.rover.T o.rover.R o.wheelL.R o.wheelR.R ...
     o.chute.T o.chute.R o.chute.S o.lines.T o.lines.R o.lines.S ...
     o.env.T o.env.R o.env.S o.stabi.S o.ground.T o.cam.T o.cam.R];
try
    hud = arliss_viz_hud(hud, tv, o, xd(:)', phase, goalState, camLog(:)', todStartH, V, x0(:)', gnss(:)', F, flightMode);
catch err                                   % 窓を閉じられても 3D は止めない
    if isempty(hud) || ~isfield(hud, 'warned'), warning('arliss:viz:hud', '状態の窓を更新できません：%s', err.message); end
    hud = struct('warned', true);
end
end
