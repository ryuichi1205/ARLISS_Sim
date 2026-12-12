function tests = test_descent_data
%TEST_DESCENT_DATA 段階⑥：本番ログ 2 本から取り出した降下の区間（data/descent_logs.mat）
tests = functiontests(localfunctions);
end

function testFlight1Numbers(tc)
D = load(fullfile(arliss_root, 'data', 'descent_logs.mat')).D;
verifyEqual(tc, D(1).t0s, 4092, 'AbsTol', 1);
verifyEqual(tc, D(1).h0, 2365, 'AbsTol', 8);
verifyEqual(tc, D(1).tLand, 445, 'AbsTol', 2);
verifyEqual(tc, [D(1).lat0 D(1).lng0], [40.878896 -119.110856], 'AbsTol', 1e-4);
verifyEqual(tc, [D(1).latLand D(1).lngLand], [40.889803 -119.099476], 'AbsTol', 2e-5);
verifyEqual(tc, D(1).tPhase, [8403.7 9003.7 9012.7], 'AbsTol', 0.2);
verifyEqual(tc, D(1).tNichrome, [9006.7 9009.7 9012.7], 'AbsTol', 0.2);
verifyEqual(tc, D(1).bootS, 3.7, 'AbsTol', 0.1);
end

function testFlight2Numbers(tc)
D = load(fullfile(arliss_root, 'data', 'descent_logs.mat')).D;
verifyEqual(tc, D(2).t0s, 3940, 'AbsTol', 1);
verifyEqual(tc, D(2).h0, 2586, 'AbsTol', 8);
verifyEqual(tc, D(2).tLand, 425, 'AbsTol', 2);
verifyEqual(tc, [D(2).lat0 D(2).lng0], [40.873688 -119.120559], 'AbsTol', 1e-4);
verifyEqual(tc, [D(2).latLand D(2).lngLand], [40.891844 -119.106845], 'AbsTol', 2e-5);
verifyEqual(tc, D(2).tPhase, [8403.6 9003.6 9012.6], 'AbsTol', 0.2);
verifyEqual(tc, D(2).tNichrome, [9006.6 9009.6 9012.6], 'AbsTol', 0.2);
end

function testSeriesShape(tc)
% 1 秒ごと。開始点から着地の少しあとまで。高さは開始点で h0、着地後はほぼ 0
D = load(fullfile(arliss_root, 'data', 'descent_logs.mat')).D;
for k = 1:2
    verifyEqual(tc, D(k).t(1), 0);
    verifyEqual(tc, D(k).h(1), D(k).h0);
    verifyGreaterThan(tc, D(k).t(end), D(k).tLand + 30);
    verifyLessThan(tc, abs(D(k).h(end)), 2);
    verifyEqual(tc, numel(D(k).t), numel(D(k).lat));
end
end
