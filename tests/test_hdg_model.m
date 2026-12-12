classdef test_hdg_model < matlab.unittest.TestCase
    % 段階② Task 2: heading モデル（初期ずれ＋坂＋跳び、再初期化で引き直し）V5・V6
    properties
        Ts = 0.011
    end
    methods (TestClassSetup)
        function addPaths(~)
            run(fullfile(fileparts(fileparts(mfilename('fullpath'))),'startup.m'));
        end
    end
    methods (Test)
        function rampWithinRanges(tc)
            H = noJump(debugH());
            N = round(600/tc.Ts); rng(1); U = rand(5, N);
            [err, ~] = runModel(H, U, false(1,N), tc.Ts);
            tc.verifyLessThanOrEqual(abs(err(1)), 15);
            slope = abs(err(end) - err(1)) / ((N-1)*tc.Ts);
            tc.verifyGreaterThanOrEqual(slope, 0.03 - 1e-9);
            tc.verifyLessThanOrEqual(slope, 0.15 + 1e-9);
        end
        function reinitRedraws(tc)
            H = noJump(debugH());
            N = round(600/tc.Ts); rng(2); U = rand(5, N);
            k = round(300/tc.Ts); rs = false(1,N); rs(k) = true;
            [err, S] = runModel(H, U, rs, tc.Ts);
            tc.verifyLessThanOrEqual(abs(err(k)), 15);
            tc.verifyTrue(S.b0(k) ~= S.b0(k-1) || S.d(k) ~= S.d(k-1));
            other = setdiff(2:N, k);
            tc.verifyTrue(all(S.b0(other) == S.b0(other-1)));
            tc.verifyTrue(all(S.d(other) == S.d(other-1)));
        end
        function signVariesAcrossDraws(tc)
            H = debugH(); rng(3); d = zeros(1, 200);
            for i = 1:200
                hs = arliss_hdg_init();
                hs = arliss_hdg_step(hs, false, rand(5,1), tc.Ts, H);
                d(i) = hs.d;
            end
            tc.verifyGreaterThanOrEqual(mean(d > 0), 0.30);
            tc.verifyGreaterThanOrEqual(mean(d < 0), 0.30);
        end
        function noJumpsWhenLambdaZero(tc)
            H = debugH(); H.lambda_pm = 0;
            N = 10000; rng(4); U = rand(5, N);
            [~, S] = runModel(H, U, false(1,N), tc.Ts);
            tc.verifyFalse(any(S.jumpOn));
        end
        function jumpRateAndDwell(tc)
            P = arliss_params_set(arliss_params(), 0, 2); H = P.hdg;
            H.b0max = 0; H.dmin = 0; H.dmax = 0;
            N = round(3600/tc.Ts); rng(5); U = rand(5, N);
            [err, S] = runModel(H, U, false(1,N), tc.Ts);
            on = S.jumpOn;
            starts = find(on(2:end) & ~on(1:end-1)) + 1;
            tc.verifyEqual(numel(starts)/60, 105, 'RelTol', 0.20);
            tc.verifyEqual(sum(on)*tc.Ts/numel(starts), 0.11, 'RelTol', 0.20);
            A = abs(err(on));
            tc.verifyGreaterThanOrEqual(min(A), 60 - 1e-9);
            tc.verifyLessThanOrEqual(max(A), 180 + 1e-9);
        end
    end
end

function H = debugH()
P = arliss_params_set(arliss_params(), 0, 1); H = P.hdg;
end

function H = noJump(H)
H.lambda_pm = 0;
end

function [err, S] = runModel(H, U, reinit, Ts)
N = size(U, 2);
err = zeros(1, N); S.b0 = zeros(1,N); S.d = zeros(1,N); S.jumpOn = false(1,N);
hs = arliss_hdg_init();
for n = 1:N
    [hs, err(n)] = arliss_hdg_step(hs, reinit(n), U(:,n), Ts, H);
    S.b0(n) = hs.b0; S.d(n) = hs.d; S.jumpOn(n) = hs.jumpOn;
end
end
