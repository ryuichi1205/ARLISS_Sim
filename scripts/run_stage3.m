function R = run_stage3(hours, N, stopTime, calibSet)
%RUN_STAGE3 打ち上げ時刻を振って、風で決まる着地点から段階②の走行を回す
%  hours   : 打ち上げ時刻（現地 [h]）。既定 7:15
%  N       : 時刻ごとのシード数（風の乱れ・風向・着地の向き・heading・GNSS）。既定 5
%  stopTime: 走行の打ち切り [s]。既定 14400（4 h）
%  calibSet: 較正の組。既定 2（600 s ごと）
%  R.hours, R.land(i,n), R.dist0(i,n) [m], R.reached(i,n), R.tReach(i,n) [s, 未到達 NaN],
%  R.distEnd(i,n) [m], R.wall(i,n) [s], R.traj{i,n}（間引いた軌跡 [x y]）
%  R.endState{i,n} = [x y psi tEnd]（段階④：phase 5 に入った時の本当の状態）
if nargin < 1 || isempty(hours),    hours = 7:15; end
if nargin < 2 || isempty(N),        N = 5; end
if nargin < 3 || isempty(stopTime), stopTime = 14400; end
if nargin < 4 || isempty(calibSet), calibSet = 2; end
root = arliss_root();
if ~isfile(fullfile(root, 'ARLISS_Sim.slx')), build_arliss_sim(); end
LP = arliss_landing_params(); P = arliss_params();

nH = numel(hours);
R.hours = hours(:)'; R.N = N; R.stopTime = stopTime; R.calibSet = calibSet;
R.dist0 = zeros(nH, N); R.reached = false(nH, N); R.tReach = nan(nH, N);
R.distEnd = zeros(nH, N); R.wall = zeros(nH, N); R.traj = cell(nH, N); R.endState = cell(nH, N);
for i = 1:nH
    for n = 1:N
        L = arliss_landing_draw(hours(i), n, LP);
        R.land(i, n) = L;
        R.dist0(i, n) = arliss_distanceM(L.lat, L.lng, P.GOAL_LAT, P.GOAL_LNG);
        in = arliss_sim_input(3, n, calibSet, 1, n, L).setModelParameter('StopTime', num2str(stopTime));
        tic; o = sim(in); R.wall(i, n) = toc;
        S = o.simlog;
        tEnd = S.timeMs(end) / 1000;
        R.reached(i, n) = tEnd < stopTime - 1;          % phase 5 で Stop Simulation した
        if R.reached(i, n), R.tReach(i, n) = tEnd; end
        R.distEnd(i, n) = hypot(S.x(end), S.y(end));
        R.traj{i, n} = [S.x(1:50:end) S.y(1:50:end)];
        R.endState{i, n} = [S.x(end) S.y(end) S.psi(end) tEnd];
        fprintf('%5.2f h seed %d: wind %.1f m/s, land %.2f km, reached %d, t %.0f s, end %.0f m (%.1f s)\n', ...
            hours(i), n, L.windSpeed, R.dist0(i,n)/1000, R.reached(i,n), tEnd, R.distEnd(i,n), R.wall(i,n));
    end
end
plot_stage3(R);
end
