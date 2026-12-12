classdef (TestTags = {'slow'}) test_v3_v4 < matlab.unittest.TestCase
    % V3: 理想 heading ならゴールに着く / V4: 本番ログ heading を再生すると本番と同じく西へ逸れる
    properties
        R
        P
    end
    methods (TestClassSetup)
        function runBoth(tc)
            run(fullfile(fileparts(fileparts(mfilename('fullpath'))),'startup.m'));
            tc.P = arliss_params();
            tc.R = run_stage1();
        end
    end
    methods (Test)
        function v3ReachesGoalApproach(tc)
            L = tc.R.v3;
            tEnd = L.timeMs(end)/1000;
            tc.verifyLessThan(tEnd, tc.R.v3StopTime - 1, 'phase 5 で止まっていない');
            ref = 4112/0.80;
            tc.verifyGreaterThanOrEqual(tEnd, 0.8*ref);
            tc.verifyLessThanOrEqual(tEnd, 1.5*ref);
            d = arliss_distanceM(L.lat(end), L.lng(end), tc.P.GOAL_LAT, tc.P.GOAL_LNG);
            tc.verifyLessThanOrEqual(d, 3);
        end
        function v4ReplayedHeadingNeverReachesGoal(tc)
            % 再生 heading は車体の回転と切り離されている（開ループ）ので、
            % その場で旋回を繰り返すだけでゴールに近づけない。西への逸れの再現は段階②（BNO055 モデル）で行う。
            L = tc.R.v4;
            tc.verifyFalse(any(L.phase >= 5));
            d0 = hypot(L.x(1), L.y(1));
            tc.verifyGreaterThan(hypot(L.x(end), L.y(end)), d0 - 500);
        end
    end
end
