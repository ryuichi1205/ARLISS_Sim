function [o, S] = arliss_viz_pose(tv, xd, x0, S, A, V, F)
%ARLISS_VIZ_POSE 3D の各アクターの位置・向きを決める（見た目だけ）
%  tv ：3D 側の時刻 [s]（シミュレーションの時刻そのもの）
%  xd ：tPre 秒前の機体の状態 [東; 北; 真方位 deg; 左輪 rad/s; 右輪 rad/s]
%  x0 ：着地点の状態（同じ並び）
%  S  ：前のコマから持ち越す状態（wheel = タイヤの角度 [rad]、camYaw = 視点の向き [rad]）。[] なら作る
%  o  ：struct。T = 位置 [m]（東, 北, 上）、R = 向き [rad]（roll, pitch, yaw：右手系、yaw は東から反時計回り）、S = 拡大率
%  区間：tv < tPre は演出（降下 → 着地 → 分離 → スタビライザ展開）。それ以降は xd をそのまま描く
%  F  ：段階⑥。降下を計算しているとき struct('h' 高さ [m], 'n1', 'n2' ニクロムの通電, 'phase')。省略か [] なら上の演出
%       F があるとき：位置・高さは計算どおり（xd と F.h）。着地で立つ動きは h が 0 になった時刻から、
%       エンベロープ分離はニクロムの通電が始まった時刻から始める（動きそのものは演出）。xd は遅らせていない今の状態
flight = nargin >= 7 && ~isempty(F);
if isempty(S)
    S = struct('wheel', [0 0], 'camYaw', deg2rad(90 - x0(3)), 'tLand', NaN, 'tSep', NaN, 'land', [x0(1) x0(2)]);
end
tiny = [1 1 1]*1e-3;                       % 見せない部品は小さくして地下へ
gone = [0 0 -50];
t1 = V.tDesc; t2 = t1 + V.tLand; t3 = t2 + V.tSep; t4 = t3 + V.tStab;
land = [x0(1) x0(2)]; yaw0 = deg2rad(90 - x0(3));
ts = tv;                                              % 演出の時間割の上での時刻
if flight
    t3 = t2 + V.tSepFlight; t4 = t3 + V.tStab;
    yaw0 = deg2rad(90 - xd(3));
    if F.h <= 0 && isnan(S.tLand), S.tLand = tv; S.land = [xd(1) xd(2)]; end
    if ~isnan(S.tLand) && isnan(S.tSep) && (F.n1 > 0 || F.n2 > 0 || F.phase >= 3), S.tSep = tv; end
    if F.h > 0
        ts = 0; land = [xd(1) xd(2)];                 % 降下中
    elseif isnan(S.tSep)
        ts = min(t1 + (tv - S.tLand), t2); land = S.land;   % 着地して立つ → エンベロープが付いたまま待つ
    else
        ts = t2 + (tv - S.tSep); land = S.land;       % 分離 → スタビライザ展開 → 走行
    end
end
wdir = [sind(V.windToDeg) cosd(V.windToDeg)];        % 流される向き（東, 北）
zc = A.wheelR_m;                                      % 車軸の高さ

o.phaseName = '';
if ts < t4 && ~flight
    pos = land; yaw = yaw0;
else
    pos = [xd(1) xd(2)]; yaw = deg2rad(90 - xd(3));
    S.wheel = S.wheel + [xd(4) xd(5)] * V.Ts;
end
g = arliss_viz_height(pos(1), pos(2));
[pitchG, rollG] = groundTilt(pos, yaw);

% ---- 機体・パラシュート・エンベロープ・スタビライザ
chuteRest = [land + wdir*1.3, arliss_viz_height(land(1) + wdir(1)*1.3, land(2) + wdir(2)*1.3) + 0.05];
envRest   = [land + wdir*0.55, arliss_viz_height(land(1), land(2)) + 0.03];
if ts < t1                                            % 降下
    if flight
        h = F.h;                                      % 計算の高さ・位置
    else
        rem = t1 - tv; h = V.vDesc * rem;
        pos = land - wdir * V.windSpeed * rem;
    end
    sw = deg2rad(V.swayDeg) * sin(2*pi*tv/3.1);
    o.rover.T = [pos, h + 0.10]; o.rover.R = [pi/2 + sw, 0.4*sw, yaw0];
    o.chute.T = [pos + 0.25*sin(sw)*[1 0], h + 0.10 + A.chuteLine]; o.chute.R = [0.5*sw 0.3*sw 0]; o.chute.S = [1 1 1];
    o.lines.S = [1 1 1];
    o.env.T = bodyCentre(o.rover, zc); o.env.R = o.rover.R; o.env.S = [1 1 1];
    o.stabi.S = [0.05 1 0.05];
    o.phaseName = '降下（演出）';
elseif ts < t2                                        % 着地：横倒しから車輪で立つ。傘は風下に倒れる
    k = smooth((ts - t1) / V.tLand);
    o.rover.T = [land, g + 0.10*(1 - k)]; o.rover.R = [(pi/2)*(1 - k) + rollG*k, pitchG*k, yaw0];
    c0 = [land, g + 0.10 + A.chuteLine];
    o.chute.T = c0 + (chuteRest - c0)*k; o.chute.R = [0 deg2rad(75)*k deg2rad(90 - V.windToDeg)]; o.chute.S = [1 1 1 - 0.6*k];
    o.lines.S = tiny;
    o.env.T = bodyCentre(o.rover, zc); o.env.R = o.rover.R; o.env.S = [1 1 1];
    o.stabi.S = [0.05 1 0.05];
    o.phaseName = '着地（演出）';
else
    o.rover.T = [pos, g]; o.rover.R = [rollG, pitchG, yaw];
    o.chute.T = chuteRest; o.chute.R = [0 deg2rad(75) deg2rad(90 - V.windToDeg)]; o.chute.S = [1 1 0.4];
    o.lines.S = tiny;
    if ts < t3                                        % 分離：袋がゆるんで風下へ外れる
        k = smooth((ts - t2) / (t3 - t2));
        e0 = [land, g + zc];
        o.env.T = e0 + (envRest - e0)*k; o.env.R = [0 0 yaw0]; o.env.S = [1 + 0.5*k, 1, max(1 - 0.85*k, 0.15)];
        o.stabi.S = [0.05 1 0.05];
        o.phaseName = 'エンベロープ分離（演出）';
    else
        o.env.T = envRest; o.env.R = [0 0 yaw0]; o.env.S = [1.5 1 0.15];
        if ts < t4                                    % スタビライザが伸びる
            k = smooth((ts - t3) / V.tStab);
            o.stabi.S = [0.05 + 0.95*k, 1, 0.05 + 0.95*k];
            o.phaseName = 'スタビライザ展開（演出）';
        else
            o.stabi.S = [1 1 1];
        end
    end
end
if ~isfield(o.chute, 'S'), o.chute.S = [1 1 1]; end
o.wheelL.R = [0 S.wheel(1) 0]; o.wheelR.R = [0 S.wheel(2) 0];
if ts < t2, o.lines.T = o.chute.T; o.lines.R = o.chute.R; else, o.lines.T = gone; o.lines.R = [0 0 0]; end

% ---- 細かい地面の板：40 m ごとに機体について行く（高さの式が 40 m 周期なので継ぎ目は出ない）
o.ground.T = [round(o.rover.T(1:2) / A.groundTile) * A.groundTile, 0];

% ---- 視点（機体の後ろ上。向きはゆっくり追う）
a = min(V.Ts / V.chaseTau, 1);
S.camYaw = S.camYaw + a * wrapPi(yaw - S.camYaw);
cy = S.camYaw; Rz = [cos(cy) -sin(cy); sin(cy) cos(cy)];
if ts < t1
    k = 0;
elseif ts < t3
    k = smooth((ts - t1) / (t3 - t1));               % 着地してから、引いた位置 → 追いかける位置へ寄る
else
    k = 1;
end
off = V.descCam + (V.chase - V.descCam)*k;
base = o.rover.T;
if ts < t1, look = base + [0 0 0.55*A.chuteLine]; else, lk = V.chaseLook; look = [base(1:2) + (Rz*lk(1:2)')', base(3) + lk(3) + (1 - k)*0.5]; end
camPos = [base(1:2) + (Rz*off(1:2)')', base(3) + off(3)];
camPos(3) = max(camPos(3), arliss_viz_height(camPos(1), camPos(2)) + 0.12);
d = look - camPos;
o.cam.T = camPos;
o.cam.R = [0, -atan2(d(3), hypot(d(1), d(2))), atan2(d(2), d(1))];
o.sim = tv >= t4;                                     % true = シミュレーションの結果を描いている
if flight
    o.sim = true;
    names = {'パラシュートで降下中', '着地', 'エンベロープ分離', 'スタビライザ展開', ''};
    o.phaseName = names{1 + (ts >= t1) + (ts >= t2 && ~isnan(S.tSep)) + (ts >= t3) + (ts >= t4)};
    if ts >= t2 && isnan(S.tSep), o.phaseName = '着地して待機（エンベロープの中）'; end
    o.land = [NaN NaN]; if ~isnan(S.tLand), o.land = S.land; end
end
end

function c = bodyCentre(r, zc)
% 機体の中心（車軸の真ん中）の世界での位置。roll と yaw だけ考える
ro = r.R(1); ya = r.R(3);
v = [0; -zc*sin(ro); zc*cos(ro)];
c = r.T + [cos(ya)*v(1) - sin(ya)*v(2), sin(ya)*v(1) + cos(ya)*v(2), v(3)];
end

function k = smooth(k)
k = min(max(k, 0), 1); k = k*k*(3 - 2*k);
end

function a = wrapPi(a)
a = mod(a + pi, 2*pi) - pi;
end

function [pitch, roll] = groundTilt(pos, yaw)
% 地面の傾きに合わせた車体の傾き（pitch：前下がりが正、roll：右下がりが正）
e = 0.08; f = [cos(yaw) sin(yaw)]; l = [-sin(yaw) cos(yaw)];
h = @(p) arliss_viz_height(p(1), p(2));
pitch = -atan((h(pos + e*f) - h(pos - e*f)) / (2*e));
roll  =  atan((h(pos + e*l) - h(pos - e*l)) / (2*e));
end
