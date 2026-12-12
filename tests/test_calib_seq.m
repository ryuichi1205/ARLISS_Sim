classdef test_calib_seq < matlab.unittest.TestCase
    % 段階② Task 3: 定期較正シーケンス（phase_gnss_run.cpp の写し）V7・V9
    properties
        P
        Pon
    end
    methods (TestClassSetup)
        function setup(tc)
            run(fullfile(fileparts(fileparts(mfilename('fullpath'))),'startup.m'));
            tc.P   = arliss_params();
            tc.Pon = arliss_params_set(tc.P, 1, 1);
        end
    end
    methods (Test)
        function sequenceOrderAndDurations(tc)
            R = runSeq(tc, tc.Pon, 120000, @(t, cmdPrev) pivotGyro(cmdPrev), 1000);
            st = R.calib; t = R.t; te = R.tEnter;
            % DRIVING 10 s → REINIT
            k1 = find(st == 1, 1);
            tc.verifyEqual(t(k1) - te, 10000, 'AbsTol', 11);
            % REINIT 3.4 s（STOP）→ GYRO
            k2 = find(st == 2, 1);
            tc.verifyEqual(t(k2) - t(k1), 3400, 'AbsTol', 11);
            tc.verifyTrue(all(R.cmd(k1:k2) == 0));
            % GYRO 30 s（STOP）→ TURNING
            k3 = find(st == 3, 1);
            tc.verifyEqual(t(k3) - t(k2), 30000, 'AbsTol', 11);
            tc.verifyTrue(all(R.cmd(k2:k3-1) == 0));
            % TURNING：右 PIVOT 16 回 → 左 PIVOT_LEFT 16 回、切れ目は STOP 1 ステップ
            k4 = find(st == 4, 1);
            c = R.cmd(k3:k4-1);
            runs = runLengths(c);
            piv = runs(runs(:,1) ~= 0, 1);
            tc.verifyEqual(piv', [5*ones(1,16) 9*ones(1,16)]);
            stops = runs(runs(:,1) == 0, 2);
            tc.verifyTrue(all(stops == 1));
            % BACKING 3 s（BACKWARD）→ DRIVING
            k5 = find(st(k4:end) == 0, 1) + k4 - 1;
            tc.verifyEqual(t(k5) - t(k4), 3000, 'AbsTol', 11);
            tc.verifyEqual(R.cmd(k4), 0);              % 最後の旋回の切れ目（STOP）で BACKING に入る
            tc.verifyTrue(all(R.cmd(k4+1:k5) == 2));   % 満了ステップも BACKWARD（実機どおり return 前に駆動）
        end
        function reinitPulseOnce(tc)
            R = runSeq(tc, tc.Pon, 60000, @(t, cmdPrev) pivotGyro(cmdPrev), 1000);
            k = find(R.pulse);
            tc.verifyEqual(numel(k), 1);
            tc.verifyEqual(R.calib(k), 1);
            tc.verifyEqual(R.calib(k-1), 0);
        end
        function drivingToReinitSameStep(tc)
            R = runSeq(tc, tc.Pon, 25000, @(t, cmdPrev) 0, 1000);   % ESCAPE 10 s ＋ DRIVING 10 s を越える
            k = find(R.calib == 1, 1);
            tc.verifyEqual(R.calib(k-1), 0);
            tc.verifyEqual(R.cmd(k), 0);
            tc.verifyTrue(R.pulse(k));
        end
        function turnTimeout(tc)
            R = runSeq(tc, tc.Pon, 90000, @(t, cmdPrev) 0, 1000);   % 回れない（gyro=0）。TURNING 開始は 53.4 s
            k3 = find(R.calib == 3, 1);
            kb = find(R.calib(k3:end) == 0, 1) + k3 - 1;
            tc.verifyEqual(R.t(kb) - R.t(k3), 20000, 'AbsTol', 11);
            tc.verifyEqual(R.cmd(k3), 0);              % GYRO→TURNING の切替ステップは STOP
            tc.verifyTrue(all(R.cmd(k3+1:kb-1) == 5));
            tc.verifyEqual(R.cmd(kb), 0);
        end
        function goalDuringCalib(tc)
            % GYRO 中（GNSS_RUN 開始 +20 s）にゴール 2 m 以内へ置くと 3 s 後に phase 5
            P = tc.Pon; st = arliss_fsw_init(0); t = 0;
            far = sensAt(P, 1000); near = sensAt(P, 2);
            while true
                s = far; if t >= 30000, s = near; end
                [st, out] = arliss_fsw_step(st, s, t, P);
                if out.phase == 5 || t > 60000, break; end
                t = t + 11;
            end
            tc.verifyEqual(out.phase, 5);
            tc.verifyEqual(t - 30000, 3000, 'AbsTol', 22);
        end
        function offKeepsStage1Behaviour(tc)
            R = runSeq(tc, tc.P, 60000, @(t, cmdPrev) 0, 1000);
            tc.verifyTrue(all(R.calib == 0));
            tc.verifyFalse(any(R.pulse));
            tc.verifyTrue(all(R.cmd(R.t > R.tEnter) == 1));   % 正面向き＝ずっと FORWARD
        end
    end
end

function R = runSeq(~, P, dur, gyroFn, distEast)
st = arliss_fsw_init(0); s = sensAt(P, distEast);
t = 0; cmdPrev = 0; n = 0; N = ceil(dur/11) + 1;
R.t = zeros(1,N); R.cmd = zeros(1,N); R.calib = zeros(1,N); R.pulse = false(1,N); R.tEnter = NaN;
while t <= dur
    s.gyroZ = gyroFn(t, cmdPrev);
    [st, out] = arliss_fsw_step(st, s, t, P);
    n = n + 1;
    R.t(n) = t; R.cmd(n) = out.motorCmd; R.calib(n) = out.calibState; R.pulse(n) = out.reinitPulse ~= 0;
    if isnan(R.tEnter) && out.phase == 4, R.tEnter = t; end
    cmdPrev = out.motorCmd; t = t + 11;
end
R.t = R.t(1:n); R.cmd = R.cmd(1:n); R.calib = R.calib(1:n); R.pulse = R.pulse(1:n);
% ESCAPE の 10 s は較正対象外なので GNSS_RUN 以降だけ残す
k = R.t >= R.tEnter;
R.t = R.t(k); R.cmd = R.cmd(k); R.calib = R.calib(k); R.pulse = R.pulse(k);
end

function g = pivotGyro(cmdPrev)
% 直前の指令が PIVOT なら実機並みの角速度（右回り負）
g = 0;
if cmdPrev == 5, g = -415; elseif cmdPrev == 9, g = 415; end
end

function s = sensAt(P, distEast)
% ゴールから東へ distEast [m]。heading はゴール方向（＝FORWARD になる値）
lng = P.GOAL_LNG + distEast / (6371000*cosd(P.GOAL_LAT)) * 180/pi;
tgt = arliss_bearingDeg(P.GOAL_LAT, lng, P.GOAL_LAT, P.GOAL_LNG);
s = struct('lat', P.GOAL_LAT, 'lng', lng, 'gpsValid', true, ...
           'heading', tgt - P.HEADING_BIAS_CORRECTION_DEG, 'gyroZ', 0);
end

function r = runLengths(c)
% [値 長さ] の並び
e = [find(diff(c(:)') ~= 0) numel(c)];
b = [1 e(1:end-1)+1];
r = [c(b)' (e - b + 1)'];
end
