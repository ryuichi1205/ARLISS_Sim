function plot_stage6()
%PLOT_STAGE6 段階⑥の図（out/stage6_runs.mat と data/descent_logs.mat から）
%  docs/figs/stage6_altitude.png：高さと時間（計算とログ。1 回目・2 回目）
%  docs/figs/stage6_track.png   ：上から見た軌跡（計算とログ）
S = load(fullfile(arliss_root, 'out', 'stage6_runs.mat')); R = S.R;
L = load(fullfile(arliss_root, 'data', 'descent_logs.mat')); D = L.D; P = arliss_params();
figs = fullfile(arliss_root, 'docs', 'figs');
f = figure('Color', 'w', 'Position', [50 50 1000 420], 'Visible', 'off', 'WindowStyle', 'normal');
for k = 1:2
    T = R(k).simlog; t = (T.timeMs - T.timeMs(1)) / 1000; d = D(k);
    ax = subplot(1, 2, k, 'Parent', f); hold(ax, 'on'); grid(ax, 'on');
    plot(ax, d.t, d.h, 'k-', 'LineWidth', 1.5);
    plot(ax, t, T.altitude, 'r--', 'LineWidth', 1.5);
    xlim(ax, [0 d.tLand + 40]); xlabel(ax, '開始点からの時間 [s]'); ylabel(ax, '地面からの高さ [m]');
    title(ax, sprintf('%d 回目：高度の最大のずれ %.0f m', k, R(k).altErrMax));
    legend(ax, {'ログ（気圧高度）', '計算'}, 'Location', 'northeast');
end
exportgraphics(f, fullfile(figs, 'stage6_altitude.png'), 'Resolution', 110); close(f);

f = figure('Color', 'w', 'Position', [50 50 1000 460], 'Visible', 'off', 'WindowStyle', 'normal');
for k = 1:2
    T = R(k).simlog; d = D(k); iL = find(T.altitude <= 0, 1);
    X = zeros(numel(d.t), 2);
    for i = 1:numel(d.t), x = arliss_start_X0(d.lat(i), d.lng(i), 0, P); X(i, :) = x(1:2)'; end
    ax = subplot(1, 2, k, 'Parent', f); hold(ax, 'on'); grid(ax, 'on'); axis(ax, 'equal');
    plot(ax, X(d.t <= d.tLand, 1), X(d.t <= d.tLand, 2), 'k-', 'LineWidth', 1.5);
    plot(ax, T.x(1:iL), T.y(1:iL), 'r--', 'LineWidth', 1.5);
    il = find(d.t >= d.tLand, 1);
    plot(ax, X(il, 1), X(il, 2), 'kp', 'MarkerSize', 12, 'MarkerFaceColor', 'k');
    plot(ax, T.x(iL), T.y(iL), 'rp', 'MarkerSize', 12, 'MarkerFaceColor', 'r');
    xlabel(ax, '東 [m]（ゴールが 0）'); ylabel(ax, '北 [m]');
    title(ax, sprintf('%d 回目：着地点のずれ %.0f m', k, R(k).landErr));
    legend(ax, {'ログ（GNSS）', '計算', 'ログの着地点', '計算の着地点'}, 'Location', 'best');
end
exportgraphics(f, fullfile(figs, 'stage6_track.png'), 'Resolution', 110); close(f);
end
