classdef test_stage2_params < matlab.unittest.TestCase
    % 段階② Task 1: PIVOT の PWM、較正・heading の組、その場旋回の角速度（V8）
    methods (TestClassSetup)
        function addPaths(~)
            run(fullfile(fileparts(fileparts(mfilename('fullpath'))),'startup.m'));
        end
    end
    methods (Test)
        function pwmRowsForPivot(tc)
            P = arliss_params();
            % 段階④で 6〜8（低速）と 10・11（片輪）を埋めた。段階②が使う行（0〜5, 9）は変わらない
            tc.verifyEqual(size(P.PWM), [12 2]);
            tc.verifyEqual(P.PWM(1:5,:), [0 0; 255 255; -255 -255; 200 255; 255 200]);
            tc.verifyEqual(P.PWM(6,:), [255 -255]);
            tc.verifyEqual(P.PWM(7:9,:), [200 200; 90 150; 150 90]);
            tc.verifyEqual(P.PWM(10,:), [-255 255]);
            tc.verifyEqual(P.PWM(11:12,:), [0 200; 200 0]);
        end
        function calibSets(tc)
            P = arliss_params();
            c0 = arliss_params_set(P, 0, 1).calib;
            tc.verifyFalse(c0.ENABLED);
            c1 = arliss_params_set(P, 1, 1).calib;
            tc.verifyTrue(c1.ENABLED); tc.verifyTrue(c1.REINIT_ENABLED);
            tc.verifyEqual([c1.DRIVE_MS c1.REINIT_MS c1.GYRO_MS c1.TURN_COUNT c1.TURN_DEG c1.TURN_TIMEOUT_MS c1.BACK_MS], ...
                [10000 3400 30000 16 90 20000 3000]);
            c2 = arliss_params_set(P, 2, 1).calib;
            tc.verifyEqual(c2.DRIVE_MS, 600000);
            c2.DRIVE_MS = c1.DRIVE_MS;
            tc.verifyEqual(c2, c1);
            tc.verifyEqual(fieldnames(c0), fieldnames(c1));
        end
        function hdgSets(tc)
            P = arliss_params();
            h1 = arliss_params_set(P, 0, 1).hdg;
            h2 = arliss_params_set(P, 0, 2).hdg;
            tc.verifyEqual(h1.lambda_pm, 5);
            tc.verifyEqual(h2.lambda_pm, 105);
            for h = [h1 h2]
                tc.verifyEqual([h.b0max h.dmin h.dmax h.tauJ h.Amin h.Amax], [15 0.03 0.15 0.11 60 180]);
            end
        end
        function pivotYawRateMatchesLog(tc)
            tc.verifyEqual(steadyYaw(255, -255), -415, 'RelTol', 0.10);
            tc.verifyEqual(steadyYaw(-255, 255), 415, 'RelTol', 0.10);
        end
        function differentialTurnUnchanged(tc)
            tc.verifyEqual(steadyYaw(255, 200), -60.8, 'RelTol', 0.10);
        end
    end
end

function r = steadyYaw(pL, pR)
P = arliss_params(); M = arliss_motor_consts(P.motor);
x = zeros(5,1);
for n = 1:3000
    x = x + 0.001*arliss_plant_deriv(x, pL, pR, P, M);
end
[~, ~, r] = arliss_plant_outputs(x, P);
end
