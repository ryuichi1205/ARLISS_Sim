classdef (TestTags = {'slow'}) test_stage2_compare < matlab.unittest.TestCase
    % 段階② Task 5（V10）: 4 条件 × N シードの比較が最後まで回り、表と図が出る
    properties
        S
    end
    methods (TestClassSetup)
        function runSmall(tc)
            run(fullfile(fileparts(fileparts(mfilename('fullpath'))),'startup.m'));
            od = fullfile(arliss_root(), 'out');
            f = fullfile(od, {'stage2_final.png', 'stage2_rate.png'});
            for i = 1:2, if isfile(f{i}), delete(f{i}); end, end
            tc.S = run_stage2(2, 600);
        end
    end
    methods (Test)
        function fourConditionsTwoSeedsEach(tc)
            S = tc.S;
            tc.verifyEqual(numel(S), 4);
            for k = 1:4
                tc.verifyEqual(numel(S(k).reached), 2);
                tc.verifyEqual(size(S(k).finalXY), [2 2]);
                tc.verifyTrue(all(isfinite(S(k).finalXY(:))));
                tc.verifyEqual(numel(S(k).tReach), 2);
            end
            tc.verifyEqual({S.cond}, {'較正なし・跳びデバッグ並み', '較正なし・跳び本番並み', ...
                                      '較正あり・跳びデバッグ並み', '較正あり・跳び本番並み'});
        end
        function figuresWritten(tc)
            od = fullfile(arliss_root(), 'out');
            tc.verifyTrue(isfile(fullfile(od, 'stage2_final.png')));
            tc.verifyTrue(isfile(fullfile(od, 'stage2_rate.png')));
        end
    end
end
