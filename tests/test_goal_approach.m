classdef test_goal_approach < matlab.unittest.TestCase
    % 段階④ Task 4: ESP32 のループと Pico の GOAL_APPROACH（V22, Review 4・5）
    properties
        P
    end
    methods (TestClassSetup)
        function setup(tc)
            run(fullfile(fileparts(fileparts(mfilename('fullpath'))),'startup.m'));
            tc.P = arliss_params();
        end
    end
    methods
        function L = runGA(tc, lineFn, Tms, dtMs)
            % GOAL_APPROACH を台本の RED 行で回す。heading はピボット中だけ ±400 deg/s で回す
            if nargin < 4, dtMs = 11; end
            P = tc.P; st = arliss_fsw_init(0, 5);
            h = 0; gyro = 0; ctx.drove = false; ctx.req0 = 0;
            L = zeros(0, 6);
            for t = 0:dtMs:Tms
                s = struct('lat', P.GOAL_LAT - 2/111000, 'lng', P.GOAL_LNG, 'gpsValid', true, ...
                           'heading', h, 'gyroZ', gyro);
                [line, ctx] = lineFn(t, st, ctx);
                [st, o] = arliss_fsw_step(st, s, t, P, line);
                cmd = o.motorCmd;
                if cmd == 10, ctx.drove = true; end
                if cmd == 5, gyro = 400; elseif cmd == 9, gyro = -400; else, gyro = 0; end
                h = arliss_wrap180(h + gyro*dtMs/1000);
                L(end+1, :) = [t o.goalState cmd o.goalDone o.sweepReqCount o.phase]; %#ok<AGROW>
                if o.goalDone > 0, break; end
            end
        end
    end
    methods (Test)
        function scriptedSequence(tc)
            L = tc.runGA(@scriptA, 60000);
            % 状態の順番：DETECT(0) → ROTATE(1) → DETECT → DRIVE(2) → DETECT → CHARGE(4) → CONTACT_CHECK(5)
            g = L(:,2); ch = [g(1); g(find(diff(g)) + 1)];
            tc.verifyEqual(ch', [0 1 0 2 0 4 5]);
            tc.verifyEqual(L(end,4), 1);                       % 接触確定
            tc.verifyTrue(any(L(:,3) == 10));                  % coneX −0.3 → LEFT_ONLY
            tc.verifyTrue(any(L(:,3) == 6));                   % CHARGE は FWD_SLOW
            % 入場時の待ち：SWD が来ないので 10 s（DETECT の判断はその 0.5 s 後）
            tRot = L(find(L(:,2) == 1, 1), 1);
            tc.verifyEqual(tRot, 10500, 'AbsTol', 30);
            % 旋回後・突進後の SWEEP 待ちもそれぞれ 10 s
            for k = 1:2
                tReq = L(find(L(:,5) == k, 1), 1);
                after = L(L(:,1) > tReq & L(:,2) ~= L(find(L(:,5) == k, 1), 2), 1);
                tc.verifyEqual(after(1) - tReq, 10000, 'AbsTol', 30, sprintf('sweep %d', k));
            end
            % CHARGE は 5 s
            c = L(L(:,2) == 4 & L(:,3) == 6, 1);        % 前進している間（その後の SWEEP 待ちは除く）
            tc.verifyEqual(c(end) - c(1), 5000, 'AbsTol', 30);
        end
        function swdShortensWait(tc)
            L = tc.runGA(@scriptSwd, 30000);
            tReq = L(find(L(:,5) == 1, 1), 1);
            tNext = L(find(L(:,1) > tReq & L(:,2) == 0, 1), 1);
            tc.verifyLessThan(tNext - tReq, 2000);
        end
        function motorStopsWhileWaiting(tc)
            L = tc.runGA(@scriptA, 60000);
            tReq = L(find(L(:,5) == 1, 1), 1);
            w = L(:,1) > tReq & L(:,1) < tReq + 9900;
            tc.verifyTrue(all(L(w,3) == 0));
            w0 = L(:,1) < 9900;                                 % 入場時の待ち
            tc.verifyTrue(all(L(w0,3) == 0));
        end
        function sixRotationsThenGnss(tc)
            L = tc.runGA(@scriptZero, 200000, 20);
            g = L(:,2); ch = [g(1); g(find(diff(g)) + 1)];
            iG = find(ch == 3, 1);
            tc.verifyNotEmpty(iG);
            tc.verifyEqual(sum(ch(1:iG) == 1), 6);
            i0 = find(L(:,2) == 3, 1); i1 = i0 - 1 + find(L(i0:end,2) ~= 3, 1);   % 最初の GNSS 区間
            tc.verifyEqual(L(i1,1) - L(i0,1), 20000, 'AbsTol', 40);
            tc.verifyEqual(L(i1,2), 0);                                         % DETECT に戻る
            tc.verifyTrue(all(ismember(L(L(:,2) == 3, 3), [0 6 7 8])));   % GNSS 中は低速版か停止
        end
        function timeoutAt40min(tc)
            L = tc.runGA(@scriptZero, 2500000, 200);
            tc.verifyEqual(L(end,4), 2);
            tc.verifyEqual(L(end,1), tc.P.goal.TIMEOUT_MS, 'AbsTol', 200);
        end
        function camSweepPicksMax(tc)
            C = arliss_cam_params(); pose = [0 -3 0]; sun = [90 30];
            cs = arliss_cam_init(0);
            fc = []; aecs = [];
            for t = 0:100:8000
                req = double(t >= 3000);
                [cs, line] = arliss_cam_step(cs, t, pose, sun, req, 1, 1, C);
                fc(end+1) = line(5); aecs(end+1) = line(4); %#ok<AGROW>
            end
            % 起動時の SWEEP（6 枚 = 2.4 s）の間は RED 行が出ない
            tc.verifyEqual(fc(1:find(0:100:8000 >= 2300, 1)), zeros(1, find(0:100:8000 >= 2300, 1)));
            % 3 s の要求の後も 6 フレーム（2.4 s）の間 frameCount が増えない
            i3 = find(0:100:8000 >= 3200, 1); i5 = find(0:100:8000 >= 5400, 1);
            tc.verifyEqual(fc(i5), fc(i3));
            tc.verifyGreaterThan(fc(end), fc(i5));
            % 採用 aec は 6 候補の中で赤% 最大（同じなら先の候補）
            Lr = arliss_cam_render(pose, sun, C);
            cand = [C.exposures -1]; r = zeros(1, 6);
            for k = 1:6
                a = cand(k); if a < 0, a = arliss_cam_auto_aec(Lr, C); end
                r(k) = arliss_cam_detect(arliss_cam_to_raw(arliss_cam_expose(Lr, a, 1, sun, pose, C)), 1, C);
            end
            [~, kb] = max(r);
            tc.verifyEqual(aecs(end), cand(kb));
            tc.verifyEqual(line(6), 0);                         % sweepMode 1：SWD を送らない
        end
        function swdModeCounts(tc)
            C = arliss_cam_params(); cs = arliss_cam_init(0);
            for t = 0:100:3000
                [cs, line] = arliss_cam_step(cs, t, [0 -3 0], [90 30], 0, 1, 2, C);
            end
            tc.verifyEqual(line(6), 1);                         % 起動時の SWEEP の終わりに SWD
        end
        function fswDefaultUnchanged(tc)
            ref = load(fullfile(fileparts(mfilename('fullpath')), 'data', 'fsw_ref_phase34.mat'));
            P = arliss_params_set(arliss_params(), 2, 1); st = arliss_fsw_init(0); O = [];
            for k = 0:2000
                t = k*11; s = struct('lat', P.GOAL_LAT - 20/111000 + 1e-6*sin(k/50), 'lng', P.GOAL_LNG + 1e-6*k, ...
                    'gpsValid', true, 'heading', mod(k*0.7,360)-180, 'gyroZ', 30*sin(k/20));
                [st, o] = arliss_fsw_step(st, s, t, P);
                O(end+1,:) = [o.motorCmd o.pwmL o.pwmR o.phase o.headingDiff o.distToGoal o.reinitPulse o.calibState]; %#ok<AGROW>
            end
            tc.verifyEqual(O, ref.O);
        end
    end
end

function [line, ctx] = scriptA(~, st, ctx)
% 入場：赤 0 → 旋回後（要求 1）：赤 2%・coneX −0.3、片輪で動いたら赤 25%・中央 → 突進後（要求 2）：赤 30%
fc = 0;
switch st.sweepReqCount
    case 0, line = [0 0 0 -1 fc 0];
    case 1
        if ctx.drove, line = [25 1 0 -1 fc 0]; else, line = [2 1 -0.3 -1 fc 0]; end
    otherwise, line = [30 1 0 -1 fc 0];
end
end

function [line, ctx] = scriptSwd(t, st, ctx)
% 要求が来たら SWD を 1 回、その後 400 ms ごとに新しい RED 行
if st.sweepReqCount > ctx.req0
    if ~isfield(ctx, 'tReq'), ctx.tReq = t; end
    n = floor((t - ctx.tReq) / 400);
    line = [0 0 0 -1 max(n, 0) 1 + 0*n];
    line(6) = 1 + (st.sweepReqCount - 1);
else
    line = [0 0 0 -1 0 0];
end
end

function [line, ctx] = scriptZero(~, ~, ctx)
line = [0 0 0 -1 0 0];
end
