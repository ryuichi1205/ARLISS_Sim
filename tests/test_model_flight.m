function tests = test_model_flight
%TEST_MODEL_FLIGHT 段階⑥：モデルで、放出 → 降下 → 着地 → WAIT/DESCENT/DEPLOY → 走り出し
tests = functiontests(localfunctions);
end

function setupOnce(tc)
% 短縮・1 回目の開始点・1 回目の風で、走り出して少しあとまで 1 回だけ動かす
tc.TestData.D = load(fullfile(arliss_root, 'data', 'descent_logs.mat')).D;
out = runFlight(1, 1, 1, 560);
T = out.simlog; tc.TestData.T = T; tc.TestData.t = T.timeMs / 1000;
tc.TestData.iL = find(T.altitude <= 0, 1);
end

function testShortFlightReachesDriving(tc)
% 着地 445±2 秒、着地点がログから 30 m 以内、phase 1/2/3 が 520/530/539 秒、そのあと走り出す
d = tc.TestData; T = d.T; t = d.t; P = arliss_params();
verifyEqual(tc, t(d.iL), d.D(1).tLand, 'AbsTol', 2);
XL = arliss_start_X0(d.D(1).latLand, d.D(1).lngLand, 0, P);
verifyLessThan(tc, hypot(T.x(d.iL) - XL(1), T.y(d.iL) - XL(2)), 30);
verifyEqual(tc, [t(find(T.phase >= 1, 1)) t(find(T.phase >= 2, 1)) t(find(T.phase >= 3, 1))], [520 530 539], 'AbsTol', 0.2);
verifyEqual(tc, T.phase(end), 4);
verifyGreaterThan(tc, hypot(T.x(end) - T.x(d.iL), T.y(end) - T.y(d.iL)), 5);
end

function testStartsAtDropPoint(tc)
% 最初の行：高さ・位置が開始点、phase 0
d = tc.TestData; T = d.T; P = arliss_params();
X = arliss_start_X0(d.D(1).lat0, d.D(1).lng0, 0, P);
verifyEqual(tc, T.altitude(1), d.D(1).h0, 'AbsTol', 1);
verifyEqual(tc, [T.x(1) T.y(1)], X(1:2)', 'AbsTol', 1);
verifyEqual(tc, T.phase(1), 0);
end

function testNoJumpAtLanding(tc)
% 着地の前後 1 秒：位置が飛ばない。高さは負にならない
d = tc.TestData; T = d.T; k = abs(d.t - d.t(d.iL)) <= 1;
verifyLessThan(tc, max(hypot(diff(T.x(k)), diff(T.y(k)))), 1);
verifyGreaterThanOrEqual(tc, min(T.altitude), 0);
end

function testStandsStillUntilEscape(tc)
% 着地から ESCAPE まで：動かない
d = tc.TestData; T = d.T; k = (d.iL + 2):(find(T.phase >= 3, 1) - 1);
verifyLessThan(tc, max(hypot(T.x(k) - T.x(k(1)), T.y(k) - T.y(k(1)))), 1e-3);
verifyLessThan(tc, max(abs(T.psi(k) - T.psi(k(1)))), 0.01);
verifyTrue(tc, all(T.motorCmd(k) == 0));
end

function testNichromeColumns(tc)
% ニクロム 1 本目が 533〜536 秒、2 本目が 536〜539 秒だけ通電
d = tc.TestData; T = d.T; t = d.t;
verifyEqual(tc, [t(find(T.nichrome1On, 1)) t(find(T.nichrome1On, 1, 'last'))], [533 536], 'AbsTol', 0.25);
verifyEqual(tc, [t(find(T.nichrome2On, 1)) t(find(T.nichrome2On, 1, 'last'))], [536 539], 'AbsTol', 0.25);
verifyFalse(tc, any(T.nichrome1On & T.nichrome2On));
end

function testGnssFollowsDescent(tc)
% 降下中も GNSS は位置を測っている（開始点の近くから始まり、着地点の近くへ動く）
d = tc.TestData; T = d.T;
verifyEqual(tc, [T.lat(2) T.lng(2)], [d.D(1).lat0 d.D(1).lng0], 'AbsTol', 2e-4);
verifyEqual(tc, [T.lat(d.iL) T.lng(d.iL)], [d.D(1).latLand d.D(1).lngLand], 'AbsTol', 5e-4);
end

function testFlightClockMode2(tc)
% 本番どおりの時計：最初の時刻が開始点の時刻（電源投入から 4092 秒）。phase 0 のまま
out = runFlight(2, 1, 1, 5);
verifyEqual(tc, out.simlog.timeMs(1), 4092000, 'AbsTol', 1000);
verifyTrue(tc, all(out.simlog.phase == 0));
end

function testStillAirborneWarns(tc)
% 短縮の設定で、WAIT が終わる 520 秒より長く落ちる高さ → 警告
in = Simulink.SimulationInput('ARLISS_Sim');
verifyWarning(tc, @() arliss_flight_input(in, 1, 1, 1, [], 5000), 'arliss:flight:stillAirborne');
verifyWarningFree(tc, @() arliss_flight_input(in, 1, 1, 1));
end

function testSetupResetsFlightVars(tc)
% 前の実行の値が base に残っていても、既定に戻る
assignin('base', 'H0', 100); assignin('base', 'fswT0Ms', 5); assignin('base', 'fswWaitStartMs', 7);
arliss_sim_setup_ws();
verifyEqual(tc, [evalin('base', 'H0') evalin('base', 'fswT0Ms') evalin('base', 'fswWaitStartMs')], [0 0 0]);
verifyEqual(tc, evalin('base', 'flightMode'), 0);
end

function out = runFlight(flightMode, dropSet, windSet, stopTime)
arliss_sim_setup_ws();
if ~bdIsLoaded('ARLISS_Sim'), load_system(fullfile(arliss_root, 'ARLISS_Sim.slx')); end
in = Simulink.SimulationInput('ARLISS_Sim');
in = arliss_flight_input(in, flightMode, dropSet, windSet);
in = in.setModelParameter('StopTime', num2str(stopTime));
in = in.setPostSimFcn(@arliss_postsim);
out = sim(in);
end
