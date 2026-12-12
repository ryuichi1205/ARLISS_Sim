function plot_stage3(R)
%PLOT_STAGE3 段階③の図を out/ に保存
%  stage3_map.png  : 射場・ゴール・本番1回目の着地点・各着地点（打ち上げ時刻で色分け、未到達は ×）と軌跡
%  stage3_rate.png : 打ち上げ時刻ごとの 到達率 / 到達時間 / 着地点→ゴール距離
root = arliss_root(); od = fullfile(root, 'out');
if ~isfolder(od), mkdir(od); end
P = arliss_params(); LP = arliss_landing_params();
toXY = @(lat, lng) arliss_start_X0(lat, lng, 0, P);
site = toXY(LP.siteLat, LP.siteLng); f1 = toXY(40.889813, -119.099471);
nH = numel(R.hours); cm = parula(max(nH, 2));

f = figure('Color', 'w', 'Position', [100 100 900 800]);
ax = axes(f); hold(ax, 'on'); grid(ax, 'on'); axis(ax, 'equal');
for i = 1:nH
    for n = 1:size(R.reached, 2)
        tr = R.traj{i, n};
        plot(ax, tr(:,1), tr(:,2), '-', 'Color', [cm(i,:) 0.35], 'HandleVisibility', 'off');
    end
end
for i = 1:nH
    xy = arrayfun(@(L) toXY(L.lat, L.lng), R.land(i,:), 'UniformOutput', false);
    xy = [xy{:}];
    ok = R.reached(i, :);
    scatter(ax, xy(1, ok), xy(2, ok), 50, cm(i,:), 'filled', 'DisplayName', sprintf('%g 時（到達）', R.hours(i)));
    if any(~ok)
        scatter(ax, xy(1, ~ok), xy(2, ~ok), 70, cm(i,:), 'x', 'LineWidth', 2, 'DisplayName', sprintf('%g 時（未到達）', R.hours(i)));
    end
end
plot(ax, 0, 0, 'rp', 'MarkerSize', 18, 'MarkerFaceColor', 'r', 'DisplayName', 'ゴール');
plot(ax, site(1), site(2), 'k^', 'MarkerSize', 10, 'MarkerFaceColor', 'k', 'DisplayName', '射場');
plot(ax, f1(1), f1(2), 's', 'Color', [0.4 0.4 0.4], 'MarkerSize', 11, 'LineWidth', 1.5, 'DisplayName', '本番1回目の着地点');
xlabel(ax, '東 [m]'); ylabel(ax, '北 [m]');
title(ax, sprintf('段階③：着地点（● 到達 / × 未到達、線 = 走行軌跡）  較正の組 %d、打ち切り %.1f h', R.calibSet, R.stopTime/3600));
legend(ax, 'Location', 'eastoutside');
exportgraphics(f, fullfile(od, 'stage3_map.png'), 'Resolution', 110); close(f);

f = figure('Color', 'w', 'Position', [100 100 1400 420]);
tl = tiledlayout(f, 1, 3, 'TileSpacing', 'compact');
ax = nexttile(tl);
bar(ax, R.hours, 100*mean(R.reached, 2), 'FaceColor', [0 0.45 0.74]);
xlabel(ax, '打ち上げ時刻 [時]'); ylabel(ax, 'ゴール到達率 [%]'); ylim(ax, [0 100]); grid(ax, 'on'); title(ax, '到達率');
ax = nexttile(tl); hold(ax, 'on'); grid(ax, 'on');
for i = 1:nH
    t = R.tReach(i, R.reached(i,:));
    plot(ax, R.hours(i)*ones(size(t)), t/60, 'o', 'Color', [0 0.45 0.74]);
end
xlabel(ax, '打ち上げ時刻 [時]'); ylabel(ax, '到達時間 [分]'); title(ax, '到達時間（到達した本のみ）');
xlim(ax, [min(R.hours)-0.5 max(R.hours)+0.5]);
ax = nexttile(tl); hold(ax, 'on'); grid(ax, 'on');
for i = 1:nH
    plot(ax, R.hours(i)*ones(1, size(R.dist0,2)), R.dist0(i,:)/1000, 'o', 'Color', [0.85 0.33 0.10]);
end
yline(ax, [3 8], '--', {'3 km', '8 km'});
xlabel(ax, '打ち上げ時刻 [時]'); ylabel(ax, '着地点→ゴール [km]'); title(ax, '着地点の距離');
xlim(ax, [min(R.hours)-0.5 max(R.hours)+0.5]);
exportgraphics(f, fullfile(od, 'stage3_rate.png'), 'Resolution', 110); close(f);
end
