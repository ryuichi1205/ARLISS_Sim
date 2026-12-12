function R = run_stage6()
%RUN_STAGE6 段階⑥のまとめ実行（3D なし）。結果を out/stage6_runs.mat に残す
%  R(1) 短縮・1 回目の開始点と風：放出 → 降下 → 着地 → 展開 → 走行 → ゴール接触（goalMode 1）
%  R(2) 短縮・2 回目の開始点と風：走り出しまで
%  R(3) 短縮・1 回目の開始点・段階③の風：走り出しまで
%  R(4) 本番どおりの時計・1 回目：着地の 60 秒あとまで（通しは約 160 分ぶんあるので回さない）
%  各 R(k)：name, simlog, wall（実時間 [s]）, tLand（着地の時刻 [s]）, landErr（ログの着地点からのずれ [m]。風がログのときだけ）,
%           altErrMax（降下中の高度の最大のずれ [m]）, reached（ゴールに触れたか）, tEnd
S = load(fullfile(arliss_root, 'data', 'descent_logs.mat')); D = S.D; P = arliss_params();
C = {'短縮・1 回目・通し', 1, 1, 1, 1, 10800
     '短縮・2 回目・走り出しまで', 1, 2, 2, 0, 560
     '短縮・1 回目の開始点・段階③の風', 1, 1, 3, 0, 560
     '本番どおりの時計・1 回目・着地後 60 秒まで', 2, 1, 1, 0, 510};
arliss_sim_setup_ws();
if ~bdIsLoaded('ARLISS_Sim'), load_system(fullfile(arliss_root, 'ARLISS_Sim.slx')); end
for k = 1:size(C, 1)
    in = Simulink.SimulationInput('ARLISS_Sim');
    in = arliss_flight_input(in, C{k, 2}, C{k, 3}, C{k, 4});
    in = in.setVariable('goalMode', C{k, 5});
    in = in.setModelParameter('StopTime', num2str(C{k, 6}));
    in = in.setPostSimFcn(@arliss_postsim);
    t0 = tic; o = sim(in); T = o.simlog;
    r.name = C{k, 1}; r.simlog = T; r.wall = toc(t0);
    t = (T.timeMs - T.timeMs(1)) / 1000; iL = find(T.altitude <= 0, 1);
    r.tLand = t(iL); d = D(C{k, 3});
    r.landErr = NaN;
    if C{k, 4} == C{k, 3}
        xl = arliss_start_X0(d.latLand, d.lngLand, 0, P);
        r.landErr = hypot(T.x(iL) - xl(1), T.y(iL) - xl(2));
    end
    m = d.t <= d.tLand;
    r.altErrMax = max(abs(interp1(t, T.altitude, d.t(m), 'linear', 0) - d.h(m)));
    r.landFromGoal = hypot(T.x(iL), T.y(iL));
    r.reached = any(T.contact > 0); r.tEnd = t(end); r.phaseEnd = T.phase(end);
    r.tPhase = arrayfun(@(p) firstOrNaN(T.timeMs(T.phase >= p)) / 1000, 1:5);
    R(k) = r; %#ok<AGROW>
    fprintf('%s：着地 %.0f 秒、着地点のずれ %.0f m、高度の最大のずれ %.0f m、ゴールまで %.0f m、終わり %.0f 秒（phase %d、接触 %d）、実時間 %.0f 秒\n', ...
        r.name, r.tLand, r.landErr, r.altErrMax, r.landFromGoal, r.tEnd, r.phaseEnd, r.reached, r.wall);
end
if ~isfolder(fullfile(arliss_root, 'out')), mkdir(fullfile(arliss_root, 'out')); end
save(fullfile(arliss_root, 'out', 'stage6_runs.mat'), 'R');
end

function v = firstOrNaN(x)
if isempty(x), v = NaN; else, v = x(1); end
end
