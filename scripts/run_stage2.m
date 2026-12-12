function S = run_stage2(N, stopTime, which)
%RUN_STAGE2 段階②の比較：較正なし/あり × 跳び デバッグ並み/本番並み を N シードずつ回す
%  S(k).cond, .calibSet, .hdgSet, .reached(1×N), .tReach(1×N, 未到達 NaN) [s],
%  .finalXY(N×2) [m, ゴール基準 東・北], .traj{N}（間引いた軌跡 [x y]）, .wall(1×N) [s]
%  stopTime 既定 11098 s（本番1回目の ESCAPE＋GNSS_RUN の長さ）。図は out/ に保存
%  which: 回す条件の番号（既定 1:4）。4 条件そろったときだけ図を作る
if nargin < 1, N = 10; end
if nargin < 2, stopTime = 11098; end
if nargin < 3, which = 1:4; end
root = arliss_root();
if ~isfile(fullfile(root, 'ARLISS_Sim.slx')), build_arliss_sim(); end

conds = {'較正なし・跳びデバッグ並み', 0, 1;
         '較正なし・跳び本番並み',     0, 2;
         '較正あり・跳びデバッグ並み', 1, 1;
         '較正あり・跳び本番並み',     1, 2};
S = struct('cond', {}, 'calibSet', {}, 'hdgSet', {}, 'reached', {}, 'tReach', {}, ...
           'finalXY', {}, 'traj', {}, 'wall', {});
for k = which(:)'
    s.cond = conds{k,1}; s.calibSet = conds{k,2}; s.hdgSet = conds{k,3};
    s.reached = false(1, N); s.tReach = nan(1, N); s.finalXY = zeros(N, 2);
    s.traj = cell(1, N); s.wall = zeros(1, N);
    for n = 1:N
        in = arliss_sim_input(3, n, s.calibSet, s.hdgSet, n);
        in = in.setModelParameter('StopTime', num2str(stopTime));
        tic; o = sim(in); s.wall(n) = toc;
        L = o.simlog;
        tEnd = L.timeMs(end) / 1000;
        s.reached(n) = tEnd < stopTime - 1;            % phase 5 で Stop Simulation した
        if s.reached(n), s.tReach(n) = tEnd; end
        s.finalXY(n, :) = [L.x(end) L.y(end)];
        s.traj{n} = [L.x(1:50:end) L.y(1:50:end)];
        fprintf('%s seed %d: reached %d, t %.0f s, dist %.0f m (%.1f s)\n', s.cond, n, ...
            s.reached(n), tEnd, hypot(L.x(end), L.y(end)), s.wall(n));
    end
    S(end+1) = s; %#ok<AGROW>
end
if numel(S) == 4, plot_stage2(S); end
end
