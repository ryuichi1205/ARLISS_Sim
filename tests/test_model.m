classdef test_model < matlab.unittest.TestCase
    properties
        out
    end
    methods (TestClassSetup)
        function buildAndRun(tc)
            run(fullfile(fileparts(fileparts(mfilename('fullpath'))),'startup.m'));
            build_arliss_sim();
            in = arliss_sim_input(1, 1);          % headingMode=1（理想）, gnssSeed=1
            in = in.setModelParameter('StopTime', '60');
            tc.out = sim(in);
        end
    end
    methods (Test)
        function latLngSignalsAreDouble(tc)
            mdl = 'ARLISS_Sim';
            feval(mdl, [], [], [], 'compile');
            c = onCleanup(@() feval(mdl, [], [], [], 'term'));
            ph = get_param([mdl '/Sensors'], 'PortHandles');
            tc.verifyEqual(get_param(ph.Outport(1), 'CompiledPortDataType'), 'double');
            ph = get_param([mdl '/FlightSoftware'], 'PortHandles');
            tc.verifyEqual(get_param(ph.Outport(1), 'CompiledPortDataType'), 'double');
        end
        function escapeThenGnssRun(tc)
            L = tc.out.simlog;
            esc = L(L.timeMs < 10000, :);
            tc.verifyTrue(all(esc.phase == 3));
            tc.verifyTrue(all(esc.motorCmd == 1));
            k = find(L.phase == 4, 1);
            tc.verifyGreaterThanOrEqual(L.timeMs(k), 10000);
            tc.verifyLessThanOrEqual(L.timeMs(k), 10200);   % ログは間引き記録
        end
        function movesAboutPointNineMetersPerSecond(tc)
            L = tc.out.simlog;
            d = hypot(L.x(end) - L.x(1), L.y(end) - L.y(1));
            tc.verifyGreaterThan(d, 35);   % 0.93 m/s × 60 s ≒ 56 m（旋回・加速ぶんを差し引いた下限）
            tc.verifyLessThan(d, 60);
        end
    end
end
