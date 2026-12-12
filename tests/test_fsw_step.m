classdef test_fsw_step < matlab.unittest.TestCase
    properties
        P
    end
    methods (TestClassSetup)
        function addPaths(tc)
            run(fullfile(fileparts(fileparts(mfilename('fullpath'))),'startup.m'));
            tc.P = arliss_params();
        end
    end
    methods (Test)
        function escapeForwardThenStopOnTransition(tc)
            P = tc.P; st = arliss_fsw_init(0);
            s = tc.sensAt(1000, 0, true);           % ゴールから1 km、向きはゴール方向
            t = 0;
            while t < 10000
                [st, out] = arliss_fsw_step(st, s, t, P);
                tc.verifyEqual(out.phase, 3); tc.verifyEqual(out.motorCmd, 1);
                t = t + 11;
            end
            [st, out] = arliss_fsw_step(st, s, t, P);   % t=10010: 遷移する周期
            tc.verifyEqual(out.phase, 4);
            tc.verifyEqual(out.motorCmd, 0);           % 遷移時は STOP
            tc.verifyEqual([out.pwmL out.pwmR], [0 0]);
            [~, out] = arliss_fsw_step(st, s, t+11, P);
            tc.verifyEqual(out.motorCmd, 1);           % 次の周期から navSteerCmd（正面なので FORWARD）
            tc.verifyEqual([out.pwmL out.pwmR], [255 255]);
        end
        function nearConfirmIsTimeBased(tc)
            P = tc.P; st = tc.inGnssRun(0);
            s = tc.sensAt(2, 0, true);                 % 2 m（1秒ごとにしか変わらないGNSSを模す）
            t0 = 100000; t = t0;
            while t - t0 < 2999
                [st, out] = arliss_fsw_step(st, s, t, P);
                tc.verifyEqual(out.phase, 4);
                t = t + 11;
            end
            while out.phase == 4 && t - t0 < 3100
                [st, out] = arliss_fsw_step(st, s, t, P);
                t = t + 11;
            end
            tc.verifyEqual(out.phase, 5);
            tc.verifyGreaterThanOrEqual(t - 11 - t0, 3000);
            tc.verifyEqual(out.motorCmd, 0);
        end
        function nearTimerResetsWhenOutside(tc)
            P = tc.P; st = tc.inGnssRun(0);
            near = tc.sensAt(2, 0, true); far = tc.sensAt(4, 0, true);
            t = 100000;
            for k = 1:200, [st, ~] = arliss_fsw_step(st, near, t, P); t = t + 11; end   % 2.2 s
            [st, ~] = arliss_fsw_step(st, far, t, P); t = t + 11;                      % 1周期だけ圏外
            t1 = t;
            for k = 1:200, [st, out] = arliss_fsw_step(st, near, t, P); t = t + 11; end % さらに 2.2 s
            tc.verifyEqual(out.phase, 4);              % 合計4.4 sでも、連続は2.2 sなので未確定
            while out.phase == 4, [st, out] = arliss_fsw_step(st, near, t, P); t = t + 11; end
            tc.verifyGreaterThanOrEqual(t - 11 - t1, 3000);
        end
        function gpsInvalidIsNotNear(tc)
            P = tc.P; st = tc.inGnssRun(0);
            s = tc.sensAt(2, 0, false);
            t = 100000;
            for k = 1:400, [st, out] = arliss_fsw_step(st, s, t, P); t = t + 11; end
            tc.verifyEqual(out.phase, 4);
            tc.verifyEqual(out.motorCmd, 0);           % GPS無効は STOP
        end
        function goalApproachStubStops(tc)
            P = tc.P; st = tc.inGnssRun(0); st.phase = 5;
            [~, out] = arliss_fsw_step(st, tc.sensAt(1000, 90, true), 200000, P);
            tc.verifyEqual(out.phase, 5); tc.verifyEqual(out.motorCmd, 0);
        end
    end
    methods
        function s = sensAt(tc, distEast, headingOffset, valid)
            % ゴールから東へ distEast [m] の点。heading は「ゴール方向 + headingOffset」になる値
            P = tc.P;
            lng = P.GOAL_LNG + distEast / (6371000*cosd(P.GOAL_LAT)) * 180/pi;
            tgt = arliss_bearingDeg(P.GOAL_LAT, lng, P.GOAL_LAT, P.GOAL_LNG);
            s = struct('lat', P.GOAL_LAT, 'lng', lng, 'gpsValid', valid, ...
                       'heading', tgt - P.HEADING_BIAS_CORRECTION_DEG + headingOffset, 'gyroZ', 0);
        end
        function st = inGnssRun(~, t)
            st = arliss_fsw_init(t); st.phase = 4; st.phaseStartMs = t;
        end
    end
end
