classdef test_onewheel < matlab.unittest.TestCase
    % 段階④：片輪駆動（LEFT_ONLY / RIGHT_ONLY）の旋回量をログ 1 回分に合わせる（ユーザー判断 2026-12-05）
    %  telemetry_20260908_125520：LEFT_ONLY 474 ms → 向き 18°（ジャイロ積分 18°、最大 62°/s）
    methods (TestClassSetup)
        function setup(~)
            run(fullfile(fileparts(fileparts(mfilename('fullpath'))),'startup.m'));
        end
    end
    methods (Test)
        function leftOnlyPulseMatchesLog(tc)
            [dpsi, pk] = pulse(10, 0.474);
            tc.verifyEqual(abs(dpsi), 18, 'AbsTol', 2);
            tc.verifyLessThan(pk, 120);
        end
        function rightOnlySymmetric(tc)
            tc.verifyEqual(pulse(11, 0.474), -pulse(10, 0.474), 'AbsTol', 0.5);
        end
        function ordinaryTurnUnchanged(tc)
            % LEFT（200/255）・PIVOT は段階①②で合わせた値のまま
            P = arliss_params();
            tc.verifyEqual(P.k_yaw, 1.2827); tc.verifyEqual(P.k_pivot, 0.785);
            x = [0;0;0;20;30];
            [~, a] = arliss_plant_outputs(x, P);
            tc.verifyEqual(a, -(-P.k_yaw * P.r_w * (20 - 30) / P.W * 180/pi), 'RelTol', 1e-12);
        end
    end
end

function [dpsi, pk] = pulse(cmd, T)
P = arliss_params(); M = arliss_motor_consts(P.motor);
x = zeros(5,1); dt = 1e-4; pk = 0;
for t = 0:dt:T+1.0
    if t < T, u = P.PWM(cmd+1, :); else, u = [0 0]; end
    dx = arliss_plant_deriv(x, u(1), u(2), P, M);
    x = x + dt*dx; pk = max(pk, abs(dx(3)));
end
dpsi = x(3);
end
