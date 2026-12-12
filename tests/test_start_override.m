classdef test_start_override < matlab.unittest.TestCase
    % 段階③ Task 2: 開始点（着地点・向き）を走行シミュレーションに渡す（V14）
    methods (TestClassSetup)
        function setup(~)
            run(fullfile(fileparts(fileparts(mfilename('fullpath'))),'startup.m'));
            if ~bdIsLoaded('ARLISS_Sim') && ~isfile(fullfile(arliss_root(), 'ARLISS_Sim.slx'))
                build_arliss_sim();
            end
        end
    end
    methods (Test)
        function omittedStartUnchanged(tc)
            S = load(fullfile(arliss_root(), 'data', 'flight1_run.mat'));
            a = sim(arliss_sim_input(3,1,2,1,1).setModelParameter('StopTime','120'));
            st = struct('lat', S.init.lat0, 'lng', S.init.lng0, 'psi0', S.init.psi0_deg);
            b = sim(arliss_sim_input(3,1,2,1,1,st).setModelParameter('StopTime','120'));
            tc.verifyEqual(b.simlog, a.simlog);
        end
        function startMovesInitialPosition(tc)
            LP = arliss_landing_params(); P = arliss_params();
            L = arliss_landing_point(15, [0.5 0.5 0], LP);
            st = struct('lat', L.lat, 'lng', L.lng, 'psi0', 90);
            o = sim(arliss_sim_input(3,1,2,1,1,st).setModelParameter('StopTime','20'));
            X0 = arliss_start_X0(L.lat, L.lng, 90, P);
            tc.verifyEqual([o.simlog.x(1) o.simlog.y(1)], X0(1:2)', 'AbsTol', 1);
            esc = o.simlog(o.simlog.timeMs < 10000, :);
            tc.verifyEqual(esc.psi, 90*ones(height(esc),1), 'AbsTol', 5);
        end
    end
end
