classdef test_params < matlab.unittest.TestCase
    methods (TestClassSetup)
        function addPaths(~)
            run(fullfile(fileparts(fileparts(mfilename('fullpath'))),'startup.m'));
        end
    end
    methods (Test)
        function pwmTableMatchesFlight1(tc)
            P = arliss_params();
            tc.verifyEqual(P.PWM(4,:), [200 255]);   % LEFT
            tc.verifyEqual(P.PWM(5,:), [255 200]);   % RIGHT
            tc.verifyEqual(P.PWM(1,:), [0 0]);       % STOP
            tc.verifyEqual(P.GOAL_LAT, 40.8830334);
            tc.verifyEqual(P.GOAL_LNG, -119.14747835);
        end
        function stallTorqueInNm(tc)
            P = arliss_params();
            tc.verifyEqual(P.motor.T_stall_Nm, 8.5*0.0980665, 'AbsTol', 1e-9);
        end
        function flightLogStartsAtEscape(tc)
            S = load(fullfile(arliss_root(),'data','flight1_run.mat'));
            tc.verifyEqual(min(S.L.phase), 3);
            tc.verifyEqual(S.L.phase(1), 3);
            tc.verifyEqual(S.init.t0Ms, S.L.timeMs(1));
        end
        function startToGoalDistance(tc)
            tc.assumeTrue(exist('arliss_distanceM','file')==2);
            P = arliss_params();
            S = load(fullfile(arliss_root(),'data','flight1_run.mat'));
            d = arliss_distanceM(S.init.lat0,S.init.lng0,P.GOAL_LAT,P.GOAL_LNG);
            tc.verifyEqual(d, 4108, 'AbsTol', 5);   % 成果報告書の開始時ゴール距離
        end
    end
end
