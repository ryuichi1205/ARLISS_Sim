classdef (TestTags = {'slow'}) test_stage4_run < matlab.unittest.TestCase
    % 段階④ Task 6（V24）：掃引・図・動画が小さい試行で最後まで回る
    methods (TestClassSetup)
        function setup(~)
            run(fullfile(fileparts(fileparts(mfilename('fullpath'))),'startup.m'));
        end
    end
    methods (Test)
        function smallMapRuns(tc)
            M = run_stage4_map([2 4], [0 180], [9 16]);
            tc.verifySize(M.red, [2 2 2]);
            tc.verifyTrue(all(isfinite(M.red(:))));
            tc.verifyGreaterThan(M.red(1,1,2), M.red(1,2,2));          % 近いほど赤が多い
        end
        function smallQ2Runs(tc)
            R = run_stage4('q2', 1, 120, 1);
            r = R.runs(1);
            for f = {'confirmed','touching','falseContact','tDone','waitS','nRotate','nGnss','d0','dFirstSee','traj'}
                tc.verifyTrue(isfield(r, f{1}), f{1});
            end
            tc.verifyGreaterThanOrEqual(r.waitS, 10 - 0.2);            % 入場時の 10 s 待ち
        end
        function figuresAndVideo(tc)
            M = run_stage4_map([2 4], [0 180], [9 16]);
            R = run_stage4('q1', 1, 60, 1);
            od = fullfile(arliss_root(), 'out');
            f = fullfile(od, 'stage4_test.mp4'); if isfile(f), delete(f); end
            plot_stage4(M, R, 'test');
            tc.verifyTrue(isfile(fullfile(od, 'stage4_map_test.png')));
            tc.verifyTrue(isfile(fullfile(od, 'stage4_runs_test.png')));
            make_stage4_video(R.runs(1), f, 20);
            v = VideoReader(f);
            tc.verifyGreaterThan(v.NumFrames, 0);
        end
    end
end
