classdef test_v1_replay < matlab.unittest.TestCase
    methods (TestClassSetup)
        function addPaths(~)
            run(fullfile(fileparts(fileparts(mfilename('fullpath'))),'startup.m'));
        end
    end
    methods (Test)
        function motorCmdMatchesFlight1Log(tc)
            P = arliss_params();
            S = load(fullfile(arliss_root(),'data','flight1_run.mat'));
            G = S.L(S.L.phase == 4, :);
            n = height(G); cmd = zeros(n,1);
            for k = 1:n
                cmd(k) = arliss_navSteerCmd(G.lat(k), G.lng(k), G.lat(k) ~= 0, ...
                                            G.heading(k), P.GOAL_LAT, P.GOAL_LNG, P);
            end
            match = mean(cmd == G.motorCmd);
            fprintf('V1: motorCmd match = %.4f (%d rows)\n', match, n);
            tc.verifyGreaterThanOrEqual(match, 0.99);
        end
    end
end
