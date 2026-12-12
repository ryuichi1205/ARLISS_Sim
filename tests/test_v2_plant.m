classdef test_v2_plant < matlab.unittest.TestCase
    % 検証V2: 指令ごとの定常値が本番1回目ログ（同じ指令が2秒以上続いた区間）に±10%で合う
    properties
        P
        M
    end
    methods (TestClassSetup)
        function setupOnce(tc)
            run(fullfile(fileparts(fileparts(mfilename('fullpath'))),'startup.m'));
            tc.P = arliss_params(); tc.M = arliss_motor_consts(tc.P.motor);
        end
    end
    methods (Test)
        function forwardSpeed(tc)
            [v, r] = tc.steady(2);
            tc.verifyEqual(v, 0.931, 'RelTol', 0.10);
            tc.verifyLessThan(abs(r), 0.5);
        end
        function rightYawRate(tc)
            [~, r] = tc.steady(5);
            tc.verifyEqual(r, -60.8, 'RelTol', 0.10);
        end
        function leftYawRate(tc)
            [~, r] = tc.steady(4);
            tc.verifyEqual(r, 60.8, 'RelTol', 0.10);
        end
    end
    methods
        function [v, r] = steady(tc, row)
            P = tc.P; x = zeros(5,1); dt = 1e-3;
            for k = 1:20000
                x = x + dt*arliss_plant_deriv(x, P.PWM(row,1), P.PWM(row,2), P, tc.M);
            end
            [v, ~, r] = arliss_plant_outputs(x, P);
        end
    end
end
