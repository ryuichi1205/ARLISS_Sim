function R = run_stage1()
%RUN_STAGE1 段階①の閉ループ検証 V3（理想 heading）と V4（本番 heading 再生）を回し、図を out/ に保存
%  R.v3, R.v4: simlog（table） / R.v3StopTime, R.v4StopTime [s] / R.wall: 計算時間 [s]
root = arliss_root();
P = arliss_params();
if ~isfile(fullfile(root, 'ARLISS_Sim.slx')), build_arliss_sim(); end
S = load(fullfile(root, 'data', 'flight1_run.mat'));
L = S.L;
g = L(L.phase == 4, :);
R.v3StopTime = 3 * 3600;
R.v4StopTime = P.ESCAPE_RUN_MS/1000 + (g.timeMs(end) - g.timeMs(1))/1000;   % 本番の ESCAPE + GNSS_RUN の長さ

in(1) = arliss_sim_input(1, 1).setModelParameter('StopTime', num2str(R.v3StopTime));
in(2) = arliss_sim_input(2, 1).setModelParameter('StopTime', num2str(R.v4StopTime));
R.wall = zeros(1, 2);
for k = 1:2
    tic; o = sim(in(k)); R.wall(k) = toc;
    if k == 1, R.v3 = o.simlog; else, R.v4 = o.simlog; end
end

od = fullfile(root, 'out');
if ~isfolder(od), mkdir(od); end
f = plot_vs_log(R.v3, L, P, 'V3: 理想 heading（真方位をそのまま使う）');
exportgraphics(f, fullfile(od, 'stage1_v3.png'), 'Resolution', 120); close(f);
f = plot_vs_log(R.v4, L, P, 'V4: 本番ログの heading を再生');
exportgraphics(f, fullfile(od, 'stage1_v4.png'), 'Resolution', 120); close(f);
end
