function plot_stage2(S)
%PLOT_STAGE2 段階②の比較図を out/ に保存
%  stage2_final.png : 条件ごとの軌跡と最終位置（ゴール・開始点・本番1回目の終点を重ねる）
%  stage2_rate.png  : 条件ごとのゴール到達率と到達時間
root = arliss_root(); od = fullfile(root, 'out');
if ~isfolder(od), mkdir(od); end
P = arliss_params();
F = load(fullfile(root, 'data', 'flight1_run.mat'));
ok = F.L.lat ~= 0;
lat = F.L.lat(find(ok, 1, 'last')); lng = F.L.lng(find(ok, 1, 'last'));
RAD = pi/180; R = 6371000;
fEnd = [(lng - P.GOAL_LNG)*RAD*R*cos((lat + P.GOAL_LAT)/2*RAD), (lat - P.GOAL_LAT)*RAD*R];
x0 = S(1).traj{1}(1, :);

f = figure('Color', 'w', 'Position', [100 100 1400 1000]);
tl = tiledlayout(f, 2, 2, 'TileSpacing', 'compact');
title(tl, '段階②：最終位置（細線 = 各シードの軌跡）');
for k = 1:numel(S)
    ax = nexttile(tl); hold(ax, 'on'); grid(ax, 'on'); axis(ax, 'equal');
    for n = 1:numel(S(k).traj)
        plot(ax, S(k).traj{n}(:,1), S(k).traj{n}(:,2), '-', 'Color', [0 0.45 0.74 0.25]);
    end
    r = S(k).reached;
    plot(ax, S(k).finalXY(~r,1), S(k).finalXY(~r,2), 'x', 'Color', [0.85 0.33 0.10], 'MarkerSize', 9, 'LineWidth', 1.5);
    plot(ax, 0, 0, 'rp', 'MarkerSize', 14, 'MarkerFaceColor', 'r');
    plot(ax, x0(1), x0(2), 'ko', 'MarkerFaceColor', 'k');
    plot(ax, fEnd(1), fEnd(2), 's', 'Color', [0.4 0.4 0.4], 'MarkerSize', 10, 'LineWidth', 1.5);
    title(ax, sprintf('%s（到達 %d/%d）', S(k).cond, sum(r), numel(r)));
    xlabel(ax, '東 [m]'); ylabel(ax, '北 [m]');
    xlim(ax, [-1500 6000]); ylim(ax, [-3000 3500]);
end
lg = legend(ax, {'軌跡'}, 'Location', 'southoutside'); %#ok<NASGU>
annotation(f, 'textbox', [0.01 0.005 0.98 0.03], 'EdgeColor', 'none', 'String', ...
    '★ ゴール　● 開始点　× 未到達の最終位置　■ 本番1回目の終点');
exportgraphics(f, fullfile(od, 'stage2_final.png'), 'Resolution', 110); close(f);

f = figure('Color', 'w', 'Position', [100 100 1100 420]);
tl = tiledlayout(f, 1, 2, 'TileSpacing', 'compact');
names = categorical({S.cond}, {S.cond});
ax = nexttile(tl);
bar(ax, names, arrayfun(@(s) 100*mean(s.reached), S), 'FaceColor', [0 0.45 0.74]);
ylabel(ax, 'ゴール到達率 [%]'); ylim(ax, [0 100]); grid(ax, 'on'); title(ax, '到達率');
ax = nexttile(tl); hold(ax, 'on'); grid(ax, 'on');
for k = 1:numel(S)
    t = S(k).tReach(S(k).reached);
    if ~isempty(t)
        plot(ax, k*ones(size(t)), t/60, 'o', 'Color', [0 0.45 0.74]);
        plot(ax, k + [-0.25 0.25], median(t)/60*[1 1], 'k-', 'LineWidth', 2);
    end
end
xticks(ax, 1:numel(S)); xticklabels(ax, {S.cond}); xlim(ax, [0.5 numel(S)+0.5]);
ylabel(ax, '到達時間 [分]'); title(ax, '到達時間（黒線 = 中央値）');
exportgraphics(f, fullfile(od, 'stage2_rate.png'), 'Resolution', 110); close(f);
end
