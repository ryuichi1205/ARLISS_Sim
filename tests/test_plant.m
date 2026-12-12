classdef test_plant < matlab.unittest.TestCase
    properties
        P
        M
    end
    methods (TestClassSetup)
        function setupOnce(tc)
            run(fullfile(fileparts(fileparts(mfilename('fullpath'))),'startup.m'));
            tc.P = arliss_params();
            tc.M = arliss_motor_consts(tc.P.motor);
        end
    end
    methods (Test)
        function motorNoLoadSpeed(tc)
            mo = tc.P.motor; M = tc.M;
            % 無負荷: Kt*i = T_fric となる電流で釣り合う出力軸速度
            w = (mo.V_rated - M.R*mo.I_noload) / (M.Ke*mo.gear);
            tc.verifyEqual(w*60/(2*pi), 100, 'RelTol', 0.01);
        end
        function motorStall(tc)
            mo = tc.P.motor; M = tc.M;
            i = mo.V_rated / M.R;
            tc.verifyEqual(i, 1.8, 'RelTol', 0.01);
            tc.verifyEqual(mo.gear*(M.Kt*i - M.T_fric), mo.T_stall_Nm, 'RelTol', 0.01);
        end
        function straightRunKeepsHeading(tc)
            x = tc.sim([255 255], 20, 0);
            tc.verifyLessThan(abs(x(3)), 0.1);
            tc.verifyLessThan(abs(x(1)), 1e-6);
            tc.verifyGreaterThan(x(2), 5);
        end
        function rightCommandTurnsClockwise(tc)
            [x, r] = tc.sim([255 200], 5, 0);
            tc.verifyLessThan(r, 0);
            tc.verifyGreaterThan(x(3), 0);
            [x, r] = tc.sim([200 255], 5, 0);
            tc.verifyGreaterThan(r, 0);
            tc.verifyLessThan(x(3), 0);
        end
        function stopDecays(tc)
            x = tc.sim([255 255], 10, 0);
            x2 = tc.sim([0 0], 5, 0, x);
            tc.verifyLessThan(abs(x2(4)) + abs(x2(5)), 1e-3);
        end
    end
    methods
        function [x, r] = sim(tc, pwm, T, psi0, x0)
            if nargin < 5, x0 = [0; 0; psi0; 0; 0]; end
            dt = 1e-3; x = x0;
            for k = 1:round(T/dt)
                x = x + dt*arliss_plant_deriv(x, pwm(1), pwm(2), tc.P, tc.M);
            end
            [~, ~, r] = arliss_plant_outputs(x, tc.P);
        end
    end
end
