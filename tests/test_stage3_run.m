classdef (TestTags = {'slow'}) test_stage3_run < matlab.unittest.TestCase
    % 段階③ Task 3（V15）: 打ち上げ時刻の掃引が最後まで回り、図と表が出る
    properties
        R
    end
    methods (TestClassSetup)
        function runSmall(tc)
            run(fullfile(fileparts(fileparts(mfilename('fullpath'))),'startup.m'));
            od = fullfile(arliss_root(), 'out');
            f = fullfile(od, {'stage3_map.png', 'stage3_rate.png'});
            for i = 1:2, if isfile(f{i}), delete(f{i}); end, end
            tc.R = run_stage3([7 15], 1, 300);
        end
    end
    methods (Test)
        function shapesAndValues(tc)
            R = tc.R;
            tc.verifyEqual(size(R.reached), [2 1]);
            tc.verifyTrue(all(isfinite(R.dist0(:))));
            tc.verifyGreaterThan(R.dist0(2,1), R.dist0(1,1));   % 15 時の方が遠い
            tc.verifyTrue(all(isfinite(R.distEnd(:))));
            tc.verifyFalse(any(R.reached(:)));                  % 300 s では着かない（未到達の記録）
            tc.verifyTrue(all(isnan(R.tReach(:))));
        end
        function figuresWritten(tc)
            od = fullfile(arliss_root(), 'out');
            tc.verifyTrue(isfile(fullfile(od, 'stage3_map.png')));
            tc.verifyTrue(isfile(fullfile(od, 'stage3_rate.png')));
        end
    end
end
