function R = run_stage4(which, N, stopTime, maxRuns)
%RUN_STAGE4 段階④：GOAL_APPROACH を走らせる掃引
%  which   : 'q1'（3 m × 太陽との角度 0:45:315 × 8・12・16・18 時、コーンを正面に見て開始）
%            'q2'（段階③の 45 本が phase 5 に入った時の本当の状態から）
%            'compare'（q2 の組を sweepMode 2（SWD あり）と coneXMode 2（今のファーム）でも回す）
%  N       : q2/compare で時刻ごとに使うシード数（既定 5）
%  stopTime: 1 本の打ち切り [s]（既定 2410 = GOAL_APPROACH_TIMEOUT_MS ＋ 余裕）
%  maxRuns : 最大本数（テスト用。既定 inf）
%  R.runs(k)：条件と結果（confirmed, touching, falseContact, tDone, waitS, nRotate, nGnss, d0, dFirstSee, ...）
if nargin < 2 || isempty(N), N = 5; end
if nargin < 3 || isempty(stopTime), stopTime = 2410; end
if nargin < 4 || isempty(maxRuns), maxRuns = inf; end
root = arliss_root();
if ~isfile(fullfile(root, 'ARLISS_Sim.slx')), build_arliss_sim(); end
P = arliss_params(); C = arliss_cam_params();
tLandToDrive = (463 + 65*60 + 600 + 9) / 3600;    % 着地 → 走行開始（段階③の設計 §2）[h]
day0 = datenum(C.date);

jobs = struct('label', {}, 'X0', {}, 'todStartH', {}, 'seed', {}, 'sweepMode', {}, 'coneXMode', {}, 'hour', {});
switch which
    case 'q1'
        for hr = [8 12 16 18]
            utc = day0 + (hr - C.utcOffsetH)/24;
            az = arliss_sun_pos(utc, P.GOAL_LAT, P.GOAL_LNG);
            for ra = 0:45:315
                phi = az - ra;
                X0 = [-3*sind(phi); -3*cosd(phi); mod(phi, 360); 0; 0];
                jobs(end+1) = struct('label', sprintf('%02d 時 太陽との角度 %3d°', hr, ra), 'X0', X0, ...
                    'todStartH', hr, 'seed', 1, 'sweepMode', 1, 'coneXMode', 1, 'hour', hr); %#ok<AGROW>
            end
        end
    case {'q2', 'compare'}
        S3 = load(fullfile(root, 'out', 'stage3_R.mat')); R3 = S3.R;
        assert(isfield(R3, 'endState'), 'stage3_R.mat に endState がありません。run_stage3() を回し直してください');
        modes = [1 1];
        if strcmp(which, 'compare'), modes = [2 1; 1 2]; end
        for m = 1:size(modes, 1)
            for i = 1:numel(R3.hours)
                for n = 1:min(N, size(R3.endState, 2))
                    e = R3.endState{i, n};
                    jobs(end+1) = struct('label', sprintf('%g 時 seed %d', R3.hours(i), n), ...
                        'X0', [e(1); e(2); e(3); 0; 0], ...
                        'todStartH', R3.hours(i) + 463/3600 + tLandToDrive + e(4)/3600, ...
                        'seed', n, 'sweepMode', modes(m,1), 'coneXMode', modes(m,2), 'hour', R3.hours(i)); %#ok<AGROW>
                end
            end
        end
    otherwise
        error('which は q1 / q2 / compare');
end
jobs = jobs(1:min(end, maxRuns));

R.which = which; R.stopTime = stopTime;
for k = 1:numel(jobs)
    j = jobs(k);
    opt = struct('goalMode', 1, 'startPhase', 5, 'todStartH', j.todStartH, 'camDay0', day0, ...
                 'sweepMode', j.sweepMode, 'coneXMode', j.coneXMode, 'X0', j.X0);
    in = arliss_sim_input(3, j.seed, 0, 1, j.seed, [], opt).setModelParameter('StopTime', num2str(stopTime));
    tic; o = sim(in); wall = toc;
    S = o.simlog;
    r = summarize(S, P);
    r.label = j.label; r.hour = j.hour; r.seed = j.seed; r.sweepMode = j.sweepMode; r.coneXMode = j.coneXMode;
    r.X0 = j.X0'; r.todStartH = j.todStartH; r.wall = wall;
    ii = 1:2:height(S);   % 0.22 s ごと：[t x y psi goalState motorCmd red coneX aec]
    r.traj = [S.timeMs(ii)/1000 S.x(ii) S.y(ii) S.psi(ii) S.goalState(ii) S.motorCmd(ii) S.coneRedRatio(ii) S.coneX(ii) S.camAec(ii)];
    R.runs(k) = r; %#ok<AGROW>
    fprintf('%3d/%d %-22s sw%d cx%d: 確定 %d 触れた %d  %6.0f s  待ち %4.0f s  旋回 %2d  GNSS %d  d0 %.1f m  見えた %.1f m (%.0f s)\n', ...
        k, numel(jobs), j.label, j.sweepMode, j.coneXMode, r.confirmed, r.touching, r.tDone, r.waitS, ...
        r.nRotate, r.nGnss, r.d0, r.dFirstSee, wall);
end
end

function r = summarize(S, P)
tEnd = S.timeMs(end) / 1000;
r.tDone = tEnd;
r.confirmed = tEnd < P.goal.TIMEOUT_MS/1000 - 1;          % 接触確定で止まった（タイムアウトでない）
r.touching = S.contact(end) == 1;
r.falseContact = r.confirmed && ~r.touching;
g = S.goalState; c = S.motorCmd; dt = median(diff(S.timeMs)) / 1000;
waiting = ((g == 1 | g == 4) & c == 0);                  % ROTATE・CHARGE の後の SWEEP 待ち
i0 = find(g ~= 0 | c ~= 0, 1); if isempty(i0), i0 = numel(g); end
r.waitS = (sum(waiting) + i0 - 1) * dt;                   % ＋入場時の待ち
r.nRotate = sum(diff(g) ~= 0 & g(2:end) == 1);
r.nGnss = sum(diff(g) ~= 0 & g(2:end) == 3);
r.d0 = hypot(S.x(1), S.y(1));
k = find(S.coneRedRatio >= P.goal.RED_DRIVE_START, 1);
if isempty(k)
    r.dFirstSee = NaN; r.tFirstSee = NaN;
else
    r.dFirstSee = hypot(S.x(k), S.y(k)); r.tFirstSee = S.timeMs(k)/1000;
end
r.dEnd = hypot(S.x(end), S.y(end));
end
