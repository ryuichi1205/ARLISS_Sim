classdef test_model_stage2 < matlab.unittest.TestCase
    % 段階② Task 4: Simulink に heading モデルと較正シーケンスが入っているか
    properties
        L
    end
    methods (TestClassSetup)
        function buildAndRun(tc)
            run(fullfile(fileparts(fileparts(mfilename('fullpath'))),'startup.m'));
            build_arliss_sim();
            in = arliss_sim_input(3, 1, 1, 1, 1);   % heading モデル, gnssSeed 1, 較正 config, 跳び debug, hdgSeed 1
            in = in.setModelParameter('StopTime', '120');
            o = sim(in);
            tc.L = o.simlog;
        end
    end
    methods (Test)
        function calibSequenceRunsInModel(tc)
            L = tc.L;
            tg = L.timeMs(find(L.phase == 4, 1));
            k1 = find(L.calibState == 1, 1); k2 = find(L.calibState == 2, 1);
            tc.assertNotEmpty(k1); tc.assertNotEmpty(k2);
            tc.verifyLessThan(k1, k2);
            tc.verifyEqual(L.timeMs(k1) - tg, 10000, 'AbsTol', 200);   % ログは 0.11 s 間引き
        end
        function headingErrorResetsAtReinit(tc)
            L = tc.L;
            k1 = find(L.calibState == 1, 1);
            ok = abs(L.hdgErr) < 45;                    % 跳び中のサンプルを除く
            after = ok & (1:height(L))' > k1 & (1:height(L))' <= k1 + 5;
            tc.assertNotEmpty(find(after, 1));
            tc.verifyLessThanOrEqual(max(abs(L.hdgErr(after))), 15 + 0.15*1);
            % 引き直しで坂（または初期ずれ）が変わる：直前と直後で同じ式の続きにならない
            pre = find(ok & (1:height(L))' < k1, 3, 'last');
            slopePre = diff(L.hdgErr(pre([1 end]))) / diff(L.timeMs(pre([1 end]))/1000);
            predicted = L.hdgErr(pre(end)) + slopePre * (L.timeMs(find(after,1)) - L.timeMs(pre(end)))/1000;
            tc.verifyGreaterThan(abs(L.hdgErr(find(after,1)) - predicted), 1e-3);
        end
        function headingAlwaysWrapped(tc)
            tc.verifyGreaterThanOrEqual(min(tc.L.heading), 0);
            tc.verifyLessThan(max(tc.L.heading), 360);
        end
    end
end
