function fig = plot_vs_log(simlog, L, P, ttl)
%PLOT_VS_LOG シミュレーションと本番ログを並べる
%  (1) 軌跡（ゴール基準 東・北 [m]） (2) ゴール距離の時間変化 (3) GNSS_RUN の指令割合
if nargin < 4, ttl = ''; end
RAD = pi/180; R = 6371000;
toXY = @(lat, lng) deal((lng - P.GOAL_LNG) * RAD * R .* cos((lat + P.GOAL_LAT)/2 * RAD), ...
                        (lat - P.GOAL_LAT) * RAD * R);
[lx, ly] = toXY(L.lat, L.lng);
okL = L.lat ~= 0;                                % 未測位（0,0）を除く
tL = (L.timeMs - L.timeMs(1)) / 1000;
tS = (simlog.timeMs - simlog.timeMs(1)) / 1000;

fig = figure('Color', 'w', 'Position', [100 100 1400 450]);
tl = tiledlayout(fig, 1, 3, 'TileSpacing', 'compact');
title(tl, ttl);

ax = nexttile(tl); hold(ax, 'on'); grid(ax, 'on'); axis(ax, 'equal');
plot(ax, lx(okL), ly(okL), '-', 'Color', [0.6 0.6 0.6], 'DisplayName', '本番ログ');
plot(ax, simlog.x, simlog.y, '-', 'Color', [0 0.45 0.74], 'DisplayName', 'シミュレーション');
plot(ax, 0, 0, 'rp', 'MarkerSize', 14, 'MarkerFaceColor', 'r', 'DisplayName', 'ゴール');
plot(ax, simlog.x(1), simlog.y(1), 'ko', 'MarkerFaceColor', 'k', 'DisplayName', '開始点');
xlabel(ax, '東 [m]'); ylabel(ax, '北 [m]'); legend(ax, 'Location', 'best'); title(ax, '軌跡');

ax = nexttile(tl); hold(ax, 'on'); grid(ax, 'on');
plot(ax, tL(okL), hypot(lx(okL), ly(okL)), '-', 'Color', [0.6 0.6 0.6], 'DisplayName', '本番ログ');
plot(ax, tS, hypot(simlog.x, simlog.y), '-', 'Color', [0 0.45 0.74], 'DisplayName', 'シミュレーション');
xlabel(ax, '経過時間 [s]'); ylabel(ax, 'ゴール距離 [m]'); legend(ax, 'Location', 'best'); title(ax, 'ゴール距離');

ax = nexttile(tl);
names = {'STOP','FORWARD','BACKWARD','LEFT','RIGHT'};
share = @(c) histcounts(c, -0.5:1:4.5) / max(numel(c), 1) * 100;
b = bar(ax, categorical(names, names), ...
    [share(simlog.motorCmd(simlog.phase == 4)); share(L.motorCmd(L.phase == 4))]');
b(1).FaceColor = [0 0.45 0.74]; b(2).FaceColor = [0.6 0.6 0.6];
ylabel(ax, '割合 [%]'); legend(ax, {'シミュレーション', '本番ログ'}, 'Location', 'best');
title(ax, 'GNSS\_RUN の指令割合'); grid(ax, 'on');
end
