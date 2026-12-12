function hud = arliss_viz_hud(hud, tv, o, xd, phase, goalState, camLog, todStartH, V, x0, gnss, F, flightMode)
%ARLISS_VIZ_HUD 3D 画面の横に出す窓（地図・いまの区間と状態・ゴール前の CanSat カメラ）
%  カメラの絵はゴール前（フェーズ 5）に入ってから出す。それまでは地図と文字だけ
%  地図：GNSS の測位値（Sensors が出す緯度・経度。誤差入り）をそのまま点で足していく。着地点とゴールに印
%        ゴール前（フェーズ 5）ではゴールのまわりに拡大する
%  カメラの絵は、ファームウェアが赤の判定に使っている画像と同じ作り方（arliss_cam_render → expose → isred）。
%  赤と判定した画素を緑で示す。Unreal の 3D 画面とは別物
if isfield(hud, 'warned'), return; end
if nargin < 10, x0 = xd; end
if nargin < 11, gnss = [0 0]; end
if nargin < 12, F = []; end
if nargin < 13, flightMode = 0; end
flight = ~isempty(F);                       % 段階⑥：降下を計算している（x0 は開始点、表示は遅らせていない）
tOff = V.tPre * ~flight;
if isempty(hud) || ~isgraphics(hud.fig)
    hud = struct();
    hud.fig = figure('Name', 'ARLISS 地図 ／ 状態 ／ CanSat カメラ', 'NumberTitle', 'off', 'Color', 'w', ...
        'MenuBar', 'none', 'ToolBar', 'none', 'WindowStyle', 'normal', 'Position', [40 80 900 480]);
    hud.C = arliss_cam_params(); hud.P = arliss_params();
    % ---- 地図（横 = 経度、縦 = 緯度）
    P = hud.P; [latL, lngL] = arliss_xy2latlng(x0(1), x0(2), P);
    hud.land = [latL lngL]; hud.goal = [P.GOAL_LAT P.GOAL_LNG];
    hud.mPerDeg = [6371000*pi/180, 6371000*pi/180*cosd(P.GOAL_LAT)];      % 1 度あたり [m]（緯度, 経度）
    hud.map = axes(hud.fig, 'Position', [0.08 0.11 0.47 0.80], 'Box', 'on', 'FontSize', 8, ...
        'DataAspectRatio', [1/cosd(P.GOAL_LAT) 1 1], 'XGrid', 'on', 'YGrid', 'on');
    hold(hud.map, 'on');
    hud.trk = plot(hud.map, NaN, NaN, '-', 'Color', [0.10 0.35 0.80], 'LineWidth', 1.2);
    plot(hud.map, lngL, latL, 'p', 'MarkerSize', 13, 'MarkerFaceColor', [1.0 0.75 0.0], 'MarkerEdgeColor', 'k');
    plot(hud.map, P.GOAL_LNG, P.GOAL_LAT, '^', 'MarkerSize', 10, 'MarkerFaceColor', [0.90 0.15 0.10], 'MarkerEdgeColor', 'k');
    startName = '  着地'; if flight, startName = '  開始点'; end
    text(hud.map, lngL, latL, startName, 'FontSize', 9, 'VerticalAlignment', 'bottom');
    hud.landMark = [];
    text(hud.map, P.GOAL_LNG, P.GOAL_LAT, '  ゴール', 'FontSize', 9, 'VerticalAlignment', 'bottom');
    hud.now = plot(hud.map, NaN, NaN, 'o', 'MarkerSize', 7, 'MarkerFaceColor', [0.10 0.35 0.80], 'MarkerEdgeColor', 'w');
    xlabel(hud.map, '経度 [度]'); ylabel(hud.map, '緯度 [度]');
    hud.map.XAxis.TickLabelFormat = '%.5f'; hud.map.YAxis.TickLabelFormat = '%.5f';
    hud.map.XAxis.Exponent = 0; hud.map.YAxis.Exponent = 0;
    hud.mapTtl = title(hud.map, 'GNSS の軌跡', 'FontSize', 10);
    hud.lat = nan(1, 8000); hud.lng = nan(1, 8000); hud.n = 0; hud.zoom = -1;
    hud = mapLimits(hud, false);
    % ---- カメラと文字
    hud.ax = axes(hud.fig, 'Position', [0.61 0.45 0.36 0.47]);
    hud.blank = uint8(40*ones(hud.C.cam.W, hud.C.cam.H, 3));
    hud.im = image(hud.ax, hud.blank); axis(hud.ax, 'image', 'off');
    hud.ttl = title(hud.ax, 'CanSat カメラ（ゴール前で表示）', 'FontSize', 9);
    hud.txt = annotation(hud.fig, 'textbox', [0.60 0.02 0.39 0.38], 'EdgeColor', 'none', 'FontSize', 10, 'Interpreter', 'none');
    hud.last = ''; hud.camOn = -1;
end
if flight && isempty(hud.landMark) && isfield(o, 'land') && ~any(isnan(o.land))   % 着地したら、着地点に印
    [la, lo] = arliss_xy2latlng(o.land(1), o.land(2), hud.P);
    hud.landMark = plot(hud.map, lo, la, 'p', 'MarkerSize', 13, 'MarkerFaceColor', [0.2 0.8 0.3], 'MarkerEdgeColor', 'k');
    text(hud.map, lo, la, '  着地', 'FontSize', 9, 'VerticalAlignment', 'top');
end
% ---- 地図に測位値を足す（シミュレーションの区間だけ。測位が変わったときだけ = 1 秒に 1 点）
if o.sim && all(gnss ~= 0) && (hud.n == 0 || gnss(1) ~= hud.lat(hud.n) || gnss(2) ~= hud.lng(hud.n))
    if hud.n >= numel(hud.lat), hud.lat = [hud.lat nan(1, 8000)]; hud.lng = [hud.lng nan(1, 8000)]; end
    hud.n = hud.n + 1; hud.lat(hud.n) = gnss(1); hud.lng(hud.n) = gnss(2);
    set(hud.trk, 'XData', hud.lng(1:hud.n), 'YData', hud.lat(1:hud.n));
    set(hud.now, 'XData', gnss(2), 'YData', gnss(1));
    hud = mapLimits(hud, round(phase) == 5);
end
phNames = {'WAIT', 'DESCENT', 'DEPLOY', 'ESCAPE', 'GNSS_RUN', 'GOAL_APPROACH', 'STOP', 'REMOTE'};
gsNames = {'DETECT', 'ROTATE', 'DRIVE', 'GNSS', 'CHARGE', 'CONTACT_CHECK'};
if ~o.sim
    s = sprintf('%s\n3D の時刻 %5.1f s\n\nここはシミュレーションではなく\n演出です', o.phaseName, tv);
    showCam = false;
else
    ph = round(phase); name = '-'; if ph >= 0 && ph <= 7, name = phNames{ph+1}; end
    tSim = tv - tOff; dist = hypot(xd(1), xd(2));
    since = '着地から'; if flight, since = '開始から'; end
    s = sprintf('フェーズ %d  %s\nシミュレーション中\n%s %s\nゴールまで %.1f m', ph, name, since, hms(tSim), dist);
    if flight
        if F.h > 0, s = sprintf('%s\n高さ %.0f m', s, F.h); end
        if ~isempty(o.phaseName), s = sprintf('%s\n%s', s, o.phaseName); end
        if flightMode == 1 && ph <= 2, s = sprintf('%s\n※ 着地後の待ちを短くした設定', s); end
    end
    showCam = ph == 5;
    if showCam
        gs = round(goalState); g = '-'; if gs >= 0 && gs <= 5, g = gsNames{gs+1}; end
        a = camLog(3); aStr = sprintf('%g', a); if a < 0, aStr = '自動'; end
        s = sprintf('%s\n状態 %s   赤 %.1f %%\nconeX %+.2f   aec %s', s, g, camLog(1), camLog(2), aStr);
        if camLog(4) > 0, s = sprintf('%s\n接触', s); end
    end
end
if ~strcmp(s, hud.last), hud.txt.String = s; hud.last = s; end
if hud.camOn ~= showCam                      % ゴール前に入るまでカメラは出さず、地図を広く使う
    vis = 'off'; mapPos = [0.07 0.11 0.60 0.80]; txtPos = [0.70 0.40 0.29 0.50];
    if showCam, vis = 'on'; mapPos = [0.08 0.11 0.47 0.80]; txtPos = [0.60 0.02 0.39 0.38]; end
    set([hud.im hud.ttl], 'Visible', vis);
    hud.map.Position = mapPos; hud.txt.Position = txtPos; hud.camOn = showCam;
end
if showCam
    C = hud.C; P = hud.P; pose = xd(1:3);
    utc = datenum(C.date) + (todStartH + (tv - tOff)/3600 - C.utcOffsetH)/24;
    [az, el] = arliss_sun_pos(utc, P.GOAL_LAT, P.GOAL_LNG);
    L = arliss_cam_render(pose, [az el], C);
    aec = camLog(3); if aec < 0, aec = arliss_cam_auto_aec(L, C); end
    img = arliss_cam_expose(L, aec, 1, [az el], pose, C);
    m = arliss_cam_isred(img, C);
    g = img(:,:,2); g(m) = 255; img(:,:,2) = g;
    hud.im.CData = img;
    hud.ttl.String = 'CanSat カメラ（判定に使う画像。緑 = 赤と判定した所）';
end
drawnow limitrate
end

function hud = mapLimits(hud, nearGoal)
% 地図の範囲。ふだんは着地点・ゴール・軌跡がすべて入る範囲。ゴール前はゴールのまわりだけ
la = [hud.land(1) hud.goal(1) hud.lat(1:hud.n)]; lo = [hud.land(2) hud.goal(2) hud.lng(1:hud.n)];
if nearGoal && hud.n > 0
    k = max(1, hud.n - 15):hud.n;                               % 直近 15 秒ぶんとゴールが入るように
    r = max(8, 1.3*max(hypot((hud.lat(k) - hud.goal(1))*hud.mPerDeg(1), (hud.lng(k) - hud.goal(2))*hud.mPerDeg(2))));
    r = 2^ceil(log2(r));                                         % 範囲がこまかく揺れないよう、倍々で決める
    cLa = hud.goal(1); cLo = hud.goal(2); hLa = r; hLo = r;
    ttl = sprintf('GNSS の軌跡（ゴール前を拡大。1 辺 %d m）', round(2*r));
else
    cLa = (min(la) + max(la))/2; cLo = (min(lo) + max(lo))/2;
    hLa = max([10, 0.6*(max(la) - min(la))*hud.mPerDeg(1), 0.6*(max(lo) - min(lo))*hud.mPerDeg(2)]); hLo = hLa;   % 正方形にとる
    r = 0; ttl = 'GNSS の軌跡';
end
key = r*1e6 + round(hLa) + round(hLo)*1e-3;
if key ~= hud.zoom
    dLo = hLo/hud.mPerDeg(2); dLa = hLa/hud.mPerDeg(1);
    set(hud.map, 'XLim', cLo + [-1 1]*dLo, 'YLim', cLa + [-1 1]*dLa, ...
        'XTick', cLo + (-0.75:0.5:0.75)*dLo, 'YTick', cLa + (-0.75:0.5:0.75)*dLa);   % 目盛りは 4 本（重ならないように）
    hud.mapTtl.String = ttl; hud.zoom = key;
end
end

function s = hms(t)
t = max(t, 0); s = sprintf('%d 分 %02d 秒', floor(t/60), floor(mod(t, 60)));
end
