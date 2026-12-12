function plot_stage4(M, R, tag)
%PLOT_STAGE4 段階④の図を out/ に保存
%  M（run_stage4_map）→ stage4_map_<tag>.png：時刻ごとに 距離 × 太陽との角度 の最大赤%（白線 = Pico の検知 0.1%）
%  R（run_stage4）    → stage4_runs_<tag>.png：接触確定・時間・待ち時間・軌跡
if nargin < 3, tag = 'result'; end
od = fullfile(arliss_root(), 'out'); if ~isfolder(od), mkdir(od); end
P = arliss_params();
if ~isempty(M)
    nh = numel(M.hours); nc = min(nh, 4); nr = ceil(nh / nc);
    f = figure('Color', 'w', 'Position', [50 50 360*nc 300*nr]);
    tl = tiledlayout(f, nr, nc, 'TileSpacing', 'compact');
    for h = 1:nh
        ax = nexttile(tl);
        Z = squeeze(M.red(h, :, :));
        if isvector(Z), Z = reshape(Z, numel(M.dists), numel(M.relAz)); end
        imagesc(ax, M.relAz, M.dists, log10(max(Z, 0.01))); axis(ax, 'xy'); hold(ax, 'on');
        if numel(M.dists) > 1 && numel(M.relAz) > 1 && any(isfinite(Z(:)))
            contour(ax, M.relAz, M.dists, Z, [P.goal.RED_DRIVE_START P.goal.RED_DRIVE_START], 'w', 'LineWidth', 1.5);
        end
        clim(ax, [-2 2]); colormap(ax, turbo);
        title(ax, sprintf('%g 時（太陽 高度 %.0f°）', M.hours(h), M.sun(h, 2)));
        xlabel(ax, '太陽 − カメラの向き [°]（0 逆光 / 180 順光）'); ylabel(ax, '距離 [m]');
    end
    cb = colorbar(ax); cb.Label.String = 'log_{10} 最大赤%';
    title(tl, '静止して SWEEP したときの最大赤%（白線 = 検知 0.1%）');
    exportgraphics(f, fullfile(od, sprintf('stage4_map_%s.png', tag)), 'Resolution', 100); close(f);
end
if ~isempty(R)
    r = R.runs;
    f = figure('Color', 'w', 'Position', [50 50 1500 420]);
    tl = tiledlayout(f, 1, 3, 'TileSpacing', 'compact');
    ax = nexttile(tl); hold(ax, 'on'); grid(ax, 'on'); axis(ax, 'equal');
    th = linspace(0, 2*pi, 60); fill(ax, 0.15*cos(th), 0.15*sin(th), [0.9 0.2 0.1], 'EdgeColor', 'none');
    for k = 1:numel(r)
        col = [0 0.45 0.74]; if ~r(k).confirmed, col = [0.85 0.33 0.1]; end
        plot(ax, r(k).traj(:,2), r(k).traj(:,3), '-', 'Color', [col 0.6]);
        plot(ax, r(k).X0(1), r(k).X0(2), 'o', 'Color', col);
    end
    xlabel(ax, '東 [m]'); ylabel(ax, '北 [m]'); title(ax, '軌跡（青 = 接触確定、橙 = 確定しない）');
    ax = nexttile(tl); hold(ax, 'on'); grid(ax, 'on');
    ok = [r.confirmed];
    scatter(ax, [r(ok).d0], [r(ok).tDone]/60, 40, [0 0.45 0.74], 'filled');
    scatter(ax, [r(~ok).d0], [r(~ok).tDone]/60, 60, [0.85 0.33 0.1], 'x', 'LineWidth', 1.5);
    xlabel(ax, '引き継いだ時の距離 [m]'); ylabel(ax, '終わるまで [分]');
    title(ax, sprintf('接触確定 %d / %d 本（うち触れていない %d）', sum(ok), numel(r), sum([r.falseContact])));
    ax = nexttile(tl); hold(ax, 'on'); grid(ax, 'on');
    scatter(ax, [r.tDone]/60, [r.waitS]/60, 40, [r.nRotate], 'filled'); cb = colorbar(ax); cb.Label.String = '旋回回数';
    plot(ax, [0 40], [0 40], 'k:');
    xlabel(ax, '終わるまで [分]'); ylabel(ax, '露光の待ち [分]'); title(ax, '時間のうち露光待ちの分');
    exportgraphics(f, fullfile(od, sprintf('stage4_runs_%s.png', tag)), 'Resolution', 100); close(f);
end
end
