classdef (TestTags = {'slow'}) test_stage4_model < matlab.unittest.TestCase
    % 段階④ Task 5: モデルにつなぐ（V23, Review 5）
    properties
        S        % 通し（startPhase 5, goalMode 1）の simlog
    end
    methods (TestClassSetup)
        function runEndToEnd(tc)
            run(fullfile(fileparts(fileparts(mfilename('fullpath'))),'startup.m'));
            build_arliss_sim();
            % コーンの 2 m 南、北から右へ 10° 向いている（コーンは左 10° に見える）。13 時（太陽は南寄り＝背中側）
            opt = struct('goalMode', 1, 'startPhase', 5, 'todStartH', 13, 'X0', [0; -2; 10; 0; 0]);
            in = arliss_sim_input(3, 1, 0, 1, 1, [], opt).setModelParameter('StopTime', '600');
            o = sim(in); tc.S = o.simlog;
        end
    end
    methods (Test)
        function stage3Unchanged(tc)
            ref = load(fullfile(fileparts(mfilename('fullpath')), 'data', 'stage3_ref_300s.mat'));
            in = arliss_sim_input(3, 1, 2, 1, 1).setModelParameter('StopTime', '300');
            o = sim(in);
            tc.verifyEqual(o.simlog(:, 1:12), ref.S);
        end
        function endToEndContact(tc)
            S = tc.S;
            tc.verifyEqual(S.goalState(end) >= 0, true);
            tc.verifyLessThan(S.timeMs(end)/1000, 599);              % 接触確定で止まった
            tc.verifyEqual(S.contact(end), 1);
            tc.verifyLessThan(hypot(S.x(end), S.y(end)), 0.4);
            tc.verifyTrue(all(S.phase == 5));
        end
        function cameraLinesArrive(tc)
            S = tc.S;
            tc.verifyGreaterThan(max(S.coneRedRatio), 0);
            tc.verifyTrue(all(ismember(S.camAec, [1 3 6 12 29 -1])));
        end
        function blockedAtCone(tc)
            % 前進だけを続けても、前端がコーンの底の内側に入らない
            P = arliss_params(); M = arliss_motor_consts(P.motor);
            x = [0; -0.5; 0; 0; 0]; dt = 0.001;
            for k = 1:5000
                x = x + dt * arliss_plant_deriv(x, 255, 255, P, M, 1);
            end
            front = x(1:2) + P.ROVER_FRONT_M * [sind(x(3)); cosd(x(3))];
            tc.verifyGreaterThanOrEqual(norm(front), 0.15 - 1e-3);
            tc.verifyLessThan(norm(front), 0.2);
        end
    end
end
