function R = analyze_debug_runs()
%ANALYZE_DEBUG_RUNS デバッグ走行ログ4本＋本番1回目の heading の癖を比べる
%  ・GNSS_RUN の長さ、GOAL_APPROACH 到達
%  ・heading の跳び（1サンプルで >20°）の頻度と往復率
%  ・FORWARD 中の heading − GNSS進行方位（gnssCourseDeg, 0.5 m/s 以上）の中央値・ばらつき
%  ・較正サブ状態（gnssRunCalibState）ごとの割合と、DRIVING 区間ごとのずれの推移
%  ・BNO055 の較正レベル calSys/calMag
dl = fullfile(getenv('USERPROFILE'), 'Downloads');
files = {'デバック走行1(定期キャリブレーションを入れてゴール).CSV', ...
         'デバック走行2 (一回目の走行再現).CSV', ...
         'デバック走行3(ジャイロのキャリブレーションのみなし).CSV', ...
         'デバック走行4(開始直後に走行開始）.CSV'};
cols = {'timeMs','phase','lat','lng','heading','gyroZ','motorCmd','calSys','calGyro','calMag', ...
        'gnssCourseDeg','gnssCourseValid','rawMagHeadingDeg','gnssRunCalibState'};
R = struct([]);
for i = 1:numel(files)
    o = detectImportOptions(fullfile(dl, files{i}));
    o.SelectedVariableNames = cols;
    T = readtable(fullfile(dl, files{i}), o);
    r = summarize(T);
    r.name = files{i};
    R = [R r]; %#ok<AGROW>
    printRun(r);
end
end

function r = summarize(T)
g = T(T.phase == 4, :);
r.T = T;
r.gnssRunS = (g.timeMs(end) - g.timeMs(1)) / 1000;
r.reachedGoal = any(T.phase >= 5);
dh = mod(diff(g.heading) + 180, 360) - 180;
J = find(abs(dh) > 20);
r.jumpsPerMin = numel(J) / (r.gnssRunS / 60);
s = sign(dh(J));
r.jumpReturn = mean(s(1:end-1) ~= s(2:end));
r.cmdShare = histcounts(g.motorCmd, -0.5:1:4.5) / height(g) * 100;
r.calShare = histcounts(g.gnssRunCalibState, -0.5:1:4.5) / height(g) * 100;
% FORWARD 中の heading と GNSS 進行方位の差（進行方位は真方位なので偏角を引く）
ok = g.motorCmd == 1 & g.gnssCourseValid == 1;
e  = mod(g.heading(ok) - (g.gnssCourseDeg(ok) - 12.85) + 180, 360) - 180;
em = mod(g.rawMagHeadingDeg(ok) - (g.gnssCourseDeg(ok) - 12.85) + 180, 360) - 180;
r.errFwd = e; r.errRawMag = em; r.tFwd = (g.timeMs(ok) - g.timeMs(1)) / 1000;
r.calSysMed = median(g.calSys); r.calMagMed = median(g.calMag);
r.calMag3 = mean(g.calMag == 3) * 100;
end

function printRun(r)
fprintf('\n== %s\n', r.name);
fprintf('GNSS_RUN %.0f s, goal %d | jumps %.1f/min (return %.0f%%)\n', r.gnssRunS, r.reachedGoal, r.jumpsPerMin, 100*r.jumpReturn);
fprintf('cmd%% STOP/FWD/BWD/L/R = %s\n', mat2str(round(r.cmdShare)));
fprintf('calibState%% DRV/REINIT/GYRO/TURN/BACK = %s\n', mat2str(round(r.calShare)));
fprintf('FWD heading-COG: n=%d med %.1f IQR %.1f | rawMag-COG med %.1f IQR %.1f\n', numel(r.errFwd), ...
    median(r.errFwd), iqr(r.errFwd), median(r.errRawMag), iqr(r.errRawMag));
fprintf('calSys med %g, calMag med %g, calMag==3 %.0f%%\n', r.calSysMed, r.calMagMed, r.calMag3);
end
