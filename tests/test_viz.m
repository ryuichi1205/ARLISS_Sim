function tests = test_viz
%TEST_VIZ 段階⑤：3D 表示の計算（arliss_viz_pose）と、3D を切ったときに本体が変わらないこと
tests = functiontests(localfunctions);
end

function setupOnce(tc)
tc.TestData.A = arliss_viz_assets();
tc.TestData.V = arliss_viz_params();
tc.TestData.x0 = [-1500 800 120 0 0];
end

function testDescentEndsAtLandingPoint(tc)
% 降下の最後のコマで、機体は着地点の真上の低い所にいる
d = tc.TestData; o = arliss_viz_pose(d.V.tDesc - d.V.Ts, d.x0, d.x0, [], d.A, d.V);
verifyLessThan(tc, norm(o.rover.T(1:2) - d.x0(1:2)), 0.5);
verifyLessThan(tc, o.rover.T(3), 1.5);
verifyFalse(tc, o.sim);
end

function testDescentStartsHigh(tc)
% 降下の最初は、降下の速さ × 時間 の高さにいる
d = tc.TestData; o = arliss_viz_pose(0, d.x0, d.x0, [], d.A, d.V);
verifyEqual(tc, o.rover.T(3), d.V.vDesc*d.V.tDesc + 0.10, 'AbsTol', 1e-9);
end

function testAfterPreRollShowsDelayedState(tc)
% tPre を過ぎたら、渡された状態の位置をそのまま描く（高さは地面）
d = tc.TestData; xd = [-1490 805 100 2 2];
o = arliss_viz_pose(d.V.tPre + 1, xd, d.x0, [], d.A, d.V);
verifyEqual(tc, o.rover.T(1:2), xd(1:2));
verifyEqual(tc, o.rover.T(3), arliss_viz_height(xd(1), xd(2)), 'AbsTol', 1e-12);
verifyTrue(tc, o.sim);
verifyEqual(tc, o.stabi.S, [1 1 1]);
end

function testYawFromTrueHeading(tc)
% 真方位 0°（北）は 3D の yaw 90°（東から反時計回り）、90°（東）は yaw 0°
d = tc.TestData;
o = arliss_viz_pose(d.V.tPre + 1, [0 -10 0 0 0], d.x0, [], d.A, d.V);
verifyEqual(tc, o.rover.R(3), pi/2, 'AbsTol', 1e-12);
o = arliss_viz_pose(d.V.tPre + 1, [0 -10 90 0 0], d.x0, [], d.A, d.V);
verifyEqual(tc, o.rover.R(3), 0, 'AbsTol', 1e-12);
end

function testCameraIsBehindRover(tc)
% 視点は機体の後ろ（進む向きと逆側）にあり、機体の方を向いている
d = tc.TestData; xd = [20 -30 45 1 1]; S = [];
for k = 1:400, [o, S] = arliss_viz_pose(d.V.tPre + k*d.V.Ts, xd, d.x0, S, d.A, d.V); end
fwd = [sind(45) cosd(45)];
rel = o.cam.T(1:2) - o.rover.T(1:2);
verifyLessThan(tc, dot(rel, fwd), -0.5);
look = [cos(o.cam.R(3)) sin(o.cam.R(3))];
verifyGreaterThan(tc, dot(look, fwd), 0.95);
verifyGreaterThan(tc, o.cam.R(2), 0);          % 下向き（pitch は前下がりが正）
end

function testWheelsTurnWithWheelSpeed(tc)
% タイヤの角度は、車輪の角速度を足し込んだもの
d = tc.TestData; S = [];
for k = 1:10, [o, S] = arliss_viz_pose(d.V.tPre + k*d.V.Ts, [0 -10 0 3 -2], d.x0, S, d.A, d.V); end
verifyEqual(tc, o.wheelL.R(2), 3*10*d.V.Ts, 'AbsTol', 1e-9);
verifyEqual(tc, o.wheelR.R(2), -2*10*d.V.Ts, 'AbsTol', 1e-9);
end

function testGroundTileFollowsInWholeTiles(tc)
% 細かい地面の板は、40 m の整数倍にだけ動く
d = tc.TestData;
o = arliss_viz_pose(d.V.tPre + 1, [-1234.5 678.9 0 0 0], d.x0, [], d.A, d.V);
verifyEqual(tc, mod(o.ground.T(1:2), d.A.groundTile), [0 0]);
verifyLessThanOrEqual(tc, abs(o.ground.T(1:2) - [-1234.5 678.9]), d.A.groundTile/2*[1 1]);
end

function testHeightIsPeriodic(tc)
% 高さの式は 40 m 周期（板を動かしても継ぎ目が出ない）
x = linspace(-7, 9, 11); y = linspace(3, -8, 11);
verifyEqual(tc, arliss_viz_height(x + 40, y - 80), arliss_viz_height(x, y), 'AbsTol', 1e-12);
end

function testStepOutputLayout(tc)
% Simulink に渡す並び（51 個）。窓は出さない条件（演出の区間）で呼ぶ
d = tc.TestData;
u = arliss_viz_step(0, d.x0', d.x0', 3, 0, [0 0 -1 0], 12);
verifySize(tc, u, [1 51]);
verifyTrue(tc, all(isfinite(u)));
close(findall(0, 'Type', 'figure', 'Name', 'ARLISS 地図 ／ 状態 ／ CanSat カメラ'));
end

function testMapShowsGnssTrack(tc)
% 地図：着地点とゴールに印があり、GNSS の測位値が来るたびに軌跡が 1 点ずつ伸びる（演出の区間では伸びない）
d = tc.TestData; V = d.V; P = arliss_params();
o.sim = false; o.phaseName = '降下';
hud = arliss_viz_hud([], 1, o, d.x0', 4, 0, [0 0 -1 0], 12, V, d.x0', [0 0]);
c = onCleanup(@() close(hud.fig));
verifyEqual(tc, hud.n, 0);
[latL, lngL] = arliss_xy2latlng(d.x0(1), d.x0(2), P);
verifyEqual(tc, hud.land, [latL lngL], 'AbsTol', 1e-12);
verifyEqual(tc, hud.goal, [P.GOAL_LAT P.GOAL_LNG]);
o.sim = true;
g1 = [latL lngL] + [1e-5 2e-5]; g2 = g1 + [3e-5 -1e-5];
hud = arliss_viz_hud(hud, V.tPre + 1, o, d.x0', 4, 0, [0 0 -1 0], 12, V, d.x0', g1);
hud = arliss_viz_hud(hud, V.tPre + 1.1, o, d.x0', 4, 0, [0 0 -1 0], 12, V, d.x0', g1);   % 同じ測位は足さない
hud = arliss_viz_hud(hud, V.tPre + 2, o, d.x0', 4, 0, [0 0 -1 0], 12, V, d.x0', g2);
verifyEqual(tc, hud.n, 2);
verifyEqual(tc, [hud.trk.YData; hud.trk.XData], [g1(1) g2(1); g1(2) g2(2)]);
verifyEqual(tc, [hud.now.YData hud.now.XData], g2);
xl = hud.map.XLim; yl = hud.map.YLim;                     % 着地点もゴールも画面の中
verifyTrue(tc, all([lngL P.GOAL_LNG] > xl(1) & [lngL P.GOAL_LNG] < xl(2)));
verifyTrue(tc, all([latL P.GOAL_LAT] > yl(1) & [latL P.GOAL_LAT] < yl(2)));
end

function testVizOffByDefault(tc)
% 何も指定しなければ 3D は切（テストやまとめ実行が 3D を起動しない）
evalin('base', 'clear vizMode');
arliss_sim_setup_ws();
verifyEqual(tc, evalin('base', 'vizMode'), 0);
verifyEqual(tc, evalin('base', 'vizNDelay'), tc.TestData.V.nDelay);
end

% ---------------- 段階⑥：降下を計算で描く（F を渡したとき） ----------------
function F = flt(h, n1, n2, phase)
F = struct('h', h, 'n1', n1, 'n2', n2, 'phase', phase);
end

function testFlightPoseUsesHeight(tc)
% 降下中：機体は計算の位置・高さにいる。演出ではなくシミュレーションの表示
d = tc.TestData; xd = [-2500 1200 120 0 0];
o = arliss_viz_pose(100, xd, d.x0, [], d.A, d.V, flt(1500, 0, 0, 0));
verifyEqual(tc, o.rover.T, [xd(1) xd(2) 1500.10], 'AbsTol', 1e-9);
verifyTrue(tc, o.sim);
verifyEqual(tc, o.chute.S, [1 1 1]);
verifyGreaterThan(tc, o.chute.T(3), o.rover.T(3));
verifyEqual(tc, o.env.S, [1 1 1]);
end

function testLandedBeforeNichromeKeepsEnvelope(tc)
% 着地して立ったあと、ニクロムの通電まではエンベロープが付いたまま。スタビライザは畳んだまま
d = tc.TestData; xd = [-2500 1200 120 0 0]; S = [];
[~, S] = arliss_viz_pose(100, xd, d.x0, S, d.A, d.V, flt(3, 0, 0, 0));
for t = 101:0.1:160, [o, S] = arliss_viz_pose(t, xd, d.x0, S, d.A, d.V, flt(0, 0, 0, 0)); end
verifyEqual(tc, o.rover.T(1:2), xd(1:2));
verifyEqual(tc, o.rover.T(3), arliss_viz_height(xd(1), xd(2)), 'AbsTol', 1e-9);
verifyLessThan(tc, abs(o.rover.R(1)), 0.2);                    % 横倒しではない
verifyEqual(tc, o.env.S, [1 1 1], 'AbsTol', 1e-9);
verifyEqual(tc, o.stabi.S(1), 0.05, 'AbsTol', 1e-9);
end

function testSeparationStartsAtNichrome1(tc)
% ニクロム 1 本目の通電が始まった時刻から分離が始まり、tSepFlight 秒で外れた形になる
d = tc.TestData; V = d.V; xd = [-2500 1200 120 0 0]; S = [];
[~, S] = arliss_viz_pose(100, xd, d.x0, S, d.A, V, flt(3, 0, 0, 0));
for t = 100.1:0.1:120, [~, S] = arliss_viz_pose(t, xd, d.x0, S, d.A, V, flt(0, 0, 0, 1)); end
[o1, S] = arliss_viz_pose(120.1, xd, d.x0, S, d.A, V, flt(0, 1, 0, 2));     % 通電が始まったコマ
verifyEqual(tc, o1.env.S, [1 1 1], 'AbsTol', 1e-9);
for t = 120.2:0.1:(120.1 + V.tSepFlight + 0.05), [o, S] = arliss_viz_pose(t, xd, d.x0, S, d.A, V, flt(0, 1, 0, 2)); end
verifyEqual(tc, o.env.S, [1.5 1 0.15], 'AbsTol', 0.02);
verifyLessThan(tc, o.stabi.S(1), 0.1);
end

function testStabiAfterSeparation(tc)
% 分離が終わってから tStab 秒でスタビライザが伸びきる
d = tc.TestData; V = d.V; xd = [-2500 1200 120 0 0]; S = [];
[~, S] = arliss_viz_pose(100, xd, d.x0, S, d.A, V, flt(0, 0, 0, 1));
[~, S] = arliss_viz_pose(110, xd, d.x0, S, d.A, V, flt(0, 1, 0, 2));
o = arliss_viz_pose(110 + V.tSepFlight + V.tStab + 0.1, xd, d.x0, S, d.A, V, flt(0, 0, 0, 3));
verifyEqual(tc, o.stabi.S, [1 1 1], 'AbsTol', 1e-9);
end

function testFlightFollowsRoverAfterDeploy(tc)
% 展開のあとは、渡された状態の位置を描く。パラシュートとエンベロープは着地点に残る
d = tc.TestData; V = d.V; xl = [-2500 1200 120 0 0]; S = [];
[~, S] = arliss_viz_pose(100, xl, d.x0, S, d.A, V, flt(0, 0, 0, 1));
[~, S] = arliss_viz_pose(110, xl, d.x0, S, d.A, V, flt(0, 1, 0, 2));
o = arliss_viz_pose(200, [-2450 1230 60 3 3], d.x0, S, d.A, V, flt(0, 0, 0, 4));
verifyEqual(tc, o.rover.T(1:2), [-2450 1230]);
verifyLessThan(tc, norm(o.chute.T(1:2) - xl(1:2)), 3);
verifyLessThan(tc, norm(o.env.T(1:2) - xl(1:2)), 3);
end

function testOldShowUnchangedWithoutF(tc)
% F を渡さなければ今までの演出のまま（F = [] でも同じ）
d = tc.TestData;
for t = [5 41 46 52 80]
    a = arliss_viz_pose(t, [-1490 805 100 2 2], d.x0, [], d.A, d.V);
    b = arliss_viz_pose(t, [-1490 805 100 2 2], d.x0, [], d.A, d.V, []);
    verifyTrue(tc, isequal(a, b));
    verifyEqual(tc, a.sim, t >= d.V.tPre);
end
end

function testStepLayoutWithFlight(tc)
% 降下つきでも Simulink に渡す並びは同じ（51 個）
d = tc.TestData;
u = arliss_viz_step(0, d.x0', d.x0', 0, 0, [0 0 -1 0], 11.05, [0 0], [1500 0 0], 1);
verifySize(tc, u, [1 51]);
verifyTrue(tc, all(isfinite(u)));
verifyEqual(tc, u(3), 1500.10, 'AbsTol', 1e-9);
close(findall(0, 'Type', 'figure', 'Name', 'ARLISS 地図 ／ 状態 ／ CanSat カメラ'));
end

function testModelWiringPassesHeight(tc)
% モデルの中の呼び出し：高さ・ニクロムは 18 個の並びの 16〜18 番目（センサーが 4 個あるので 14 番目からではない）
mdl = 'ARLISS_Sim';
if ~bdIsLoaded(mdl), load_system(fullfile(arliss_root, [mdl '.slx'])); end
cfg = get_param([mdl '/Viz/On/viz_step'], 'MATLABFunctionConfiguration');
verifySubstring(tc, cfg.FunctionScript, 'd(12:13), d(16:18), fm)');
w = cellfun(@(n) str2double(get_param([mdl '/Viz/On/' n], 'PortDimensions')), {'x', 'fsw', 'cam', 'sens', 'flt'});
verifyEqual(tc, w, [5 2 4 4 3]);
end

% ---------------- 窓：ゴール前までカメラを出さない／視点の設定 ----------------
function testCameraHiddenUntilGoalPhase(tc)
% ゴール前（フェーズ 5）に入るまでカメラの絵は出さず、地図を広く使う。フェーズ 5 でカメラを出す
d = tc.TestData; V = d.V; o.sim = true; o.phaseName = '';
hud = arliss_viz_hud([], V.tPre + 1, o, d.x0', 4, 0, [0 0 -1 0], 12, V, d.x0', [0 0]);
c = onCleanup(@() close(hud.fig));
verifyEqual(tc, char(hud.im.Visible), 'off');
verifyEqual(tc, char(hud.ttl.Visible), 'off');
wide = hud.map.Position;
x5 = [-2 -1 30 0 0];
hud = arliss_viz_hud(hud, V.tPre + 2, o, x5, 5, 0, [1.5 0.1 -1 0], 12, V, d.x0', [0 0]);
verifyEqual(tc, char(hud.im.Visible), 'on');
verifyEqual(tc, char(hud.ttl.Visible), 'on');
verifyLessThan(tc, hud.map.Position(3), wide(3));
verifyLessThanOrEqual(tc, hud.map.Position(1) + hud.map.Position(3), hud.ax.Position(1));   % 地図とカメラが重ならない
end

function testCamModeDefaultIsChase(tc)
evalin('base', 'clear vizCamMode');
arliss_sim_setup_ws();
verifyEqual(tc, evalin('base', 'vizCamMode'), 0);
end

function testCamInputFreeDetachesViewer(tc)
% vizCamMode 1：画面の視点を CamRig から外す（マウスとキーで動かせる）。0：モデルのまま（CamRig に付く）
mdl = 'ARLISS_Sim';
if ~bdIsLoaded(mdl), load_system(fullfile(arliss_root, [mdl '.slx'])); end
in0 = arliss_viz_cam_input(Simulink.SimulationInput(mdl), 0, tc.TestData.x0, 0);
verifyEmpty(tc, in0.BlockParameters);
in1 = arliss_viz_cam_input(Simulink.SimulationInput(mdl), 1, tc.TestData.x0, 0);
n = {in1.BlockParameters.Name}; v = {in1.BlockParameters.Value};
verifyEqual(tc, v{strcmp(n, 'vehTag')}, 'Custom');
p = str2num(v{strcmp(n, 'FreeCameraInitialTranslation')}); %#ok<ST2NM>
verifyLessThan(tc, norm(p(1:2) - [1 -1].*tc.TestData.x0(1:2)), 10);     % 1：開始点のそば（画面の視点の座標は y が逆向き）
verifyLessThan(tc, p(3), 10);
in1 = arliss_viz_cam_input(Simulink.SimulationInput(mdl), 1, tc.TestData.x0, 1175);
v = {in1.BlockParameters.Value}; p = str2num(v{strcmp(n, 'FreeCameraInitialTranslation')}); %#ok<ST2NM>
verifyGreaterThan(tc, p(3), 1170);                              % 降下を計算するときは空の開始点のそば
in2 = arliss_viz_cam_input(Simulink.SimulationInput(mdl), 2, tc.TestData.x0, 1175);
v = {in2.BlockParameters.Value}; p = str2num(v{strcmp(n, 'FreeCameraInitialTranslation')}); %#ok<ST2NM>
verifyLessThan(tc, norm(p), 10);                                % 2：ゴールのそば
verifyEqual(tc, get_param([mdl '/Viz/On/Scene Configuration'], 'vehTag'), 'CamRig');   % モデルは書き換えない
end
