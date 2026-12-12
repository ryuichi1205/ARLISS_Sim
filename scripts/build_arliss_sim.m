function build_arliss_sim()
%BUILD_ARLISS_SIM ARLISS_Sim.slx を一から組み立てる（段階①：走行の骨格）
%  FlightSoftware(11 ms) / Sensors(11 ms) / Plant(連続) / Logger
mdl = 'ARLISS_Sim';
f = fullfile(arliss_root(), [mdl '.slx']);
if bdIsLoaded(mdl), close_system(mdl, 0); end
if isfile(f), delete(f); end
new_system(mdl);
set_param(mdl, 'SolverType', 'Fixed-step', 'Solver', 'ode3', 'FixedStep', '0.001', ...
    'StopTime', '10800', 'AutoInsertRateTranBlk', 'on', ...
    'PreLoadFcn', 'run(fullfile(fileparts(get_param(bdroot,''FileName'')),''startup.m''));', ...
    'InitFcn', 'arliss_sim_setup_ws();', 'Creator', 'ARLISS_Sim', 'ModifiedByFormat', 'ARLISS_Sim');
Ts = '0.011';

% ---------------- FlightSoftware ----------------
fsw = [mdl '/FlightSoftware'];
newSubsystem(fsw, [420 80 600 180]);
set_param(fsw, 'TreatAsAtomicUnit', 'on', 'SystemSampleTime', Ts);
add_block('simulink/Sources/In1', [fsw '/sens'], 'Position', [30 50 60 64]);
add_block('simulink/Sources/Digital Clock', [fsw '/clk'], 'SampleTime', Ts, 'Position', [20 110 70 130]);
add_block('simulink/Sources/Constant', [fsw '/calibSet'], 'Value', 'calibSet', 'Position', [20 160 70 180]);
add_block('simulink/Sources/In1', [fsw '/cam'], 'Position', [30 210 60 224]);
add_block('simulink/Sources/Constant', [fsw '/startPhase'], 'Value', 'startPhase', 'Position', [20 250 70 270]);
add_block('simulink/Sources/Constant', [fsw '/flight'], 'Value', '[flightMode fswT0Ms fswWaitStartMs]', 'Position', [20 300 70 320]);
mf = [fsw '/fsw_step'];
add_block('simulink/User-Defined Functions/MATLAB Function', mf, 'Position', [150 40 330 140]);
setScript(mf, strjoin({
 'function [out, aux] = fsw_step(sens, t, calibId, cam, startPhase, fl)'
 '% 1ループ分のフライトソフト（arliss_fsw_step）。calibId: 0 off / 1 config / 2 debug600'
 '% cam = ESP32 の RED 行 [ratio flag coneX aec frameCount swdCount]、startPhase: 3 / 5'
 '% out = [motorCmd pwmL pwmR phase headingDiff distToGoal tMs reinitPulse calibState goalState sweepReqCount goalDone]'
 '% 段階⑥：fl = [flightMode fswT0Ms fswWaitStartMs]。aux = [nichrome1On nichrome2On]'
 'persistent st'
 'P = arliss_params_flight(arliss_params_set(arliss_params(), calibId, 1), fl(1));'
 'tMs = round(t*1000) + fl(2);'
 'if isempty(st)'
 '    st = arliss_fsw_init(tMs, startPhase);'
 '    if startPhase == 0, st.phaseStartMs = fl(3); end   % WAIT に入った時刻（本番どおりの時計では電源投入の直後）'
 'end'
 's = struct(''lat'', sens(1), ''lng'', sens(2), ''gpsValid'', sens(3) ~= 0, ''heading'', sens(4), ''gyroZ'', sens(5));'
 '[st, o] = arliss_fsw_step(st, s, tMs, P, cam(:).'');'
 'out = [o.motorCmd; o.pwmL; o.pwmR; o.phase; o.headingDiff; o.distToGoal; tMs; o.reinitPulse; o.calibState; ...'
 '       o.goalState; o.sweepReqCount; o.goalDone];'
 'aux = [o.nichrome1On; o.nichrome2On];'
 }, newline));
setPortSize(mf, 'sens', '[6 1]');
setPortSize(mf, 'cam', '[6 1]');
setPortSize(mf, 'out', '[12 1]');
setPortSize(mf, 'aux', '[2 1]');
setPortSize(mf, 'fl', '[1 3]');
add_block('simulink/Sinks/Out1', [fsw '/out'], 'Position', [400 80 430 94]);
add_block('simulink/Sinks/Out1', [fsw '/aux'], 'Position', [400 120 430 134]);
add_line(fsw, 'sens/1', 'fsw_step/1');
add_line(fsw, 'clk/1', 'fsw_step/2');
add_line(fsw, 'calibSet/1', 'fsw_step/3');
add_line(fsw, 'cam/1', 'fsw_step/4');
add_line(fsw, 'startPhase/1', 'fsw_step/5');
add_line(fsw, 'flight/1', 'fsw_step/6');
add_line(fsw, 'fsw_step/1', 'out/1');
add_line(fsw, 'fsw_step/2', 'aux/1');

% ---------------- Sensors ----------------
sen = [mdl '/Sensors'];
newSubsystem(sen, [420 260 600 360]);
set_param(sen, 'TreatAsAtomicUnit', 'on', 'SystemSampleTime', Ts);
add_block('simulink/Sources/In1', [sen '/x'], 'Position', [20 40 50 54]);
add_block('simulink/Sources/In1', [sen '/reinit'], 'Position', [20 340 50 354]);
add_block('simulink/Sources/Uniform Random Number', [sen '/hdgNoise'], 'Minimum', 'zeros(1,5)', 'Maximum', 'ones(1,5)', ...
    'Seed', 'hdgSeed + (0:4)*7', 'SampleTime', Ts, 'Position', [10 380 60 410]);
add_block('simulink/Sources/Constant', [sen '/hdgSet'], 'Value', 'hdgSet', 'Position', [10 430 60 450]);
add_block('simulink/Sources/Digital Clock', [sen '/clk'], 'SampleTime', Ts, 'Position', [10 90 60 110]);
add_block('simulink/Sources/Random Number', [sen '/gnssNoise'], 'Mean', '[0 0]', 'Variance', '[1 1]', ...
    'Seed', '[gnssSeed gnssSeed+1]', 'SampleTime', Ts, 'Position', [10 140 60 170]);
add_block('simulink/Sources/Constant', [sen '/headingMode'], 'Value', 'headingMode', 'Position', [10 200 60 220]);
add_block('simulink/Math Operations/Gain', [sen '/toLogMs'], 'Gain', '1000', 'Position', [90 250 120 270]);
add_block('simulink/Sources/Constant', [sen '/t0Ms'], 'Value', 'init.t0Ms', 'Position', [90 290 140 310]);
add_block('simulink/Math Operations/Sum', [sen '/logT'], 'Inputs', '++', 'Position', [170 260 190 300]);
add_block('simulink/Lookup Tables/1-D Lookup Table', [sen '/hdgReplay'], ...
    'BreakpointsForDimension1', 'HdgT', 'Table', 'HdgV', 'ExtrapMethod', 'Clip', ...
    'Position', [220 255 280 305]);
mf = [sen '/sensors_step'];
add_block('simulink/User-Defined Functions/MATLAB Function', mf, 'Position', [330 40 510 220]);
setScript(mf, strjoin({
 'function sens = sensors_step(x, t, nz, mode, hdgLog, reinit, u, hdgId)'
 '% sens = [lat lng gpsValid heading gyroZ hdgErr]（本番 SensorData 相当＋記録用の heading 誤差）'
 '% mode: 1 理想 / 2 本番ログ再生 / 3 heading モデル（初期ずれ＋坂＋跳び、reinit で引き直し）'
 'persistent gs hs'
 'P = arliss_params_set(arliss_params(), 0, hdgId);'
 'if isempty(gs), gs = arliss_gnss_init(); end'
 'if isempty(hs), hs = arliss_hdg_init(); end'
 '[gs, m] = arliss_gnss_step(gs, x(1), x(2), round(t*1000), P, nz);'
 'hIdeal = arliss_heading_ideal(x(3), P);'
 '[hs, e] = arliss_hdg_step(hs, reinit ~= 0, u, P.Ts_ctrl, P.hdg);'
 'if mode == 2'
 '    h = mod(hdgLog, 360);'
 'elseif mode == 3'
 '    h = mod(hIdeal + e, 360);'
 'else'
 '    h = hIdeal;'
 'end'
 'hErr = mod(h - hIdeal + 180, 360) - 180;'
 '[~, ~, r] = arliss_plant_outputs(x, P);'
 'sens = [m.lat; m.lng; double(m.gpsValid); h; r; hErr];'
 }, newline));
setPortSize(mf, 'x', '[5 1]');
setPortSize(mf, 'nz', '[2 1]');
setPortSize(mf, 'u', '[5 1]');
setPortSize(mf, 'sens', '[6 1]');
add_block('simulink/Sinks/Out1', [sen '/sens'], 'Position', [570 120 600 134]);
add_line(sen, 'x/1', 'sensors_step/1');
add_line(sen, 'clk/1', 'sensors_step/2');
add_line(sen, 'gnssNoise/1', 'sensors_step/3');
add_line(sen, 'headingMode/1', 'sensors_step/4');
add_line(sen, 'clk/1', 'toLogMs/1');
add_line(sen, 'toLogMs/1', 'logT/1');
add_line(sen, 't0Ms/1', 'logT/2');
add_line(sen, 'logT/1', 'hdgReplay/1');
add_line(sen, 'hdgReplay/1', 'sensors_step/5');
add_line(sen, 'reinit/1', 'sensors_step/6');
add_line(sen, 'hdgNoise/1', 'sensors_step/7');
add_line(sen, 'hdgSet/1', 'sensors_step/8');
add_line(sen, 'sensors_step/1', 'sens/1');

% ---------------- Plant ----------------
pl = [mdl '/Plant'];
newSubsystem(pl, [820 80 1000 180]);
add_block('simulink/Sources/In1', [pl '/pwm'], 'Position', [20 50 50 64]);
mf = [pl '/plant_deriv'];
add_block('simulink/User-Defined Functions/MATLAB Function', mf, 'Position', [120 30 280 110]);
setScript(mf, strjoin({
 'function [dx, dh] = plant_deriv(x, h, pwm, goalMode, ds)'
 '% 段階⑥：h = 地面からの高さ。h > 0 は降下、h <= 0 は今までの走行の式。ds = [dropSet windSet todStartH]'
 'P = arliss_params();'
 'M = arliss_motor_consts(P.motor);'
 'Ds = arliss_descent_set(ds(1), ds(2), ds(3));'
 '[dx, dh] = arliss_flight_deriv(x, h, pwm(1), pwm(2), P, M, goalMode, Ds);'
 }, newline));
setPortSize(mf, 'x', '[5 1]');
setPortSize(mf, 'pwm', '[2 1]');
setPortSize(mf, 'dx', '[5 1]');
setPortSize(mf, 'h', '1');
setPortSize(mf, 'dh', '1');
setPortSize(mf, 'ds', '[1 3]');
add_block('simulink/Continuous/Integrator', [pl '/integ'], 'InitialCondition', 'X0', 'Position', [330 50 370 90]);
add_block('simulink/Sinks/Out1', [pl '/x'], 'Position', [430 60 460 74]);
add_line(pl, 'pwm/1', 'plant_deriv/3');
add_block('simulink/Sources/Constant', [pl '/goalMode'], 'Value', 'goalMode', 'Position', [20 120 70 140]);
add_line(pl, 'goalMode/1', 'plant_deriv/4');
% 段階⑥：高さ（初期値 H0。既定は 0 = 地面の上から始まる）
add_block('simulink/Continuous/Integrator', [pl '/integH'], 'InitialCondition', 'H0', 'Position', [330 130 370 170]);
add_block('simulink/Discontinuities/Saturation', [pl '/hFloor'], 'LowerLimit', '0', 'UpperLimit', 'inf', 'Position', [400 135 430 165]);
add_block('simulink/Sinks/Out1', [pl '/h'], 'Position', [460 143 490 157]);
add_block('simulink/Sources/Constant', [pl '/descentSet'], 'Value', '[dropSet windSet todStartH]', 'Position', [20 170 70 190]);
add_line(pl, 'descentSet/1', 'plant_deriv/5');
add_line(pl, 'plant_deriv/2', 'integH/1');
add_line(pl, 'integH/1', 'hFloor/1');
add_line(pl, 'hFloor/1', 'h/1');
add_line(pl, 'integH/1', 'plant_deriv/2', 'autorouting', 'on');
add_line(pl, 'plant_deriv/1', 'integ/1');
add_line(pl, 'integ/1', 'x/1');
add_line(pl, 'integ/1', 'plant_deriv/1', 'autorouting', 'on');

% ---------------- 配線（トップ） ----------------
addSel(mdl, 'selPWM', '[2 3]', 12, [680 115 710 145]);
add_line(mdl, 'FlightSoftware/1', 'selPWM/1');
add_line(mdl, 'selPWM/1', 'Plant/1');
add_line(mdl, 'Plant/1', 'Sensors/1', 'autorouting', 'on');
add_line(mdl, 'Sensors/1', 'FlightSoftware/1', 'autorouting', 'on');
% 再初期化の合図 FSW→Sensors（同じ 11 ms の直達ループになるので 1 ステップ遅らせる）
addSel(mdl, 'selReinit', '8', 12, [680 470 710 500]);
add_block('simulink/Discrete/Unit Delay', [mdl '/reinitDelay'], 'InitialCondition', '0', 'SampleTime', Ts, ...
    'Position', [740 470 780 500]);
add_line(mdl, 'FlightSoftware/1', 'selReinit/1', 'autorouting', 'on');
add_line(mdl, 'selReinit/1', 'reinitDelay/1');
add_line(mdl, 'reinitDelay/1', 'Sensors/2', 'autorouting', 'on');

% ---------------- Camera（段階④：ESP32 の 3D カメラ。phase 5 かつ goalMode 1 のときだけ動く） ----------------
cam = [mdl '/Camera'];
newSubsystem(cam, [420 560 600 660]);
set_param(cam, 'TreatAsAtomicUnit', 'on', 'SystemSampleTime', Ts);
add_block('simulink/Sources/In1', [cam '/x'], 'Position', [20 40 50 54]);
add_block('simulink/Sources/In1', [cam '/fsw'], 'Position', [20 90 50 104]);
add_block('simulink/Sources/Digital Clock', [cam '/clk'], 'SampleTime', Ts, 'Position', [10 140 60 160]);
add_block('simulink/Sources/Constant', [cam '/cfg'], 'Value', '[goalMode coneXMode sweepMode todStartH camDay0]', ...
    'Position', [10 190 60 210]);
mf = [cam '/cam_step'];
add_block('simulink/User-Defined Functions/MATLAB Function', mf, 'Position', [150 30 330 220]);
setScript(mf, strjoin({
 'function out = cam_step(x, fsw, t, cfg)'
 '% ESP32 のループ（arliss_cam_step）。fsw = [phase sweepReqCount]、cfg = [goalMode coneXMode sweepMode todStartH camDay0]'
 '% out = [ratio flag coneX aec frameCount swdCount contact]'
 'persistent cs on'
 'C = arliss_cam_params(); P = arliss_params();'
 'tMs = round(t*1000);'
 'if isempty(on), on = false; cs = arliss_cam_init(tMs); end'
 'active = cfg(1) == 1 && fsw(1) == 5;'
 'if active && ~on, cs = arliss_cam_init(tMs); end'
 'on = active;'
 'line = [0 0 0 -1 0 0];'
 'if active'
 '    utc = cfg(5) + (cfg(4) + t/3600 - C.utcOffsetH) / 24;'
 '    [az, el] = arliss_sun_pos(utc, P.GOAL_LAT, P.GOAL_LNG);'
 '    [cs, line] = arliss_cam_step(cs, tMs, x(1:3).'', [az el], fsw(2), cfg(2), cfg(3), C);'
 'end'
 'fr = [x(1) + P.ROVER_FRONT_M*sind(x(3)); x(2) + P.ROVER_FRONT_M*cosd(x(3))];'
 'out = [line(:); double(cfg(1) == 1 && norm(fr) <= P.CONE_R + 0.005)];'
 }, newline));
setPortSize(mf, 'x', '[5 1]');
setPortSize(mf, 'fsw', '[2 1]');
setPortSize(mf, 'cfg', '[1 5]');
setPortSize(mf, 'out', '[7 1]');
add_block('simulink/Sinks/Out1', [cam '/out'], 'Position', [400 120 430 134]);
add_line(cam, 'x/1', 'cam_step/1');
add_line(cam, 'fsw/1', 'cam_step/2');
add_line(cam, 'clk/1', 'cam_step/3');
add_line(cam, 'cfg/1', 'cam_step/4');
add_line(cam, 'cam_step/1', 'out/1');
% FSW → Camera（phase, sweepReqCount）は 1 ステップ遅らせる、Camera → FSW は RED 行の 6 個
addSel(mdl, 'selCamIn', '[4 11]', 12, [680 560 710 590]);
add_block('simulink/Discrete/Unit Delay', [mdl '/camInDelay'], 'InitialCondition', '[0;0]', 'SampleTime', Ts, ...
    'Position', [740 560 780 590]);
add_line(mdl, 'FlightSoftware/1', 'selCamIn/1', 'autorouting', 'on');
add_line(mdl, 'selCamIn/1', 'camInDelay/1');
add_line(mdl, 'camInDelay/1', 'Camera/2', 'autorouting', 'on');
add_line(mdl, 'Plant/1', 'Camera/1', 'autorouting', 'on');
addSel(mdl, 'selCamLine', '1:6', 7, [680 620 710 650]);
add_line(mdl, 'Camera/1', 'selCamLine/1', 'autorouting', 'on');
add_line(mdl, 'selCamLine/1', 'FlightSoftware/2', 'autorouting', 'on');

% ---------------- Logger ----------------
% simraw = [tMs phase | lat lng heading gyroZ | motorCmd calibState | hdgErr | x y psi | goalState | ratio coneX aec contact | h nichrome1 nichrome2]（0.11 s ごと）
addSel(mdl, 'selFsw', '[7 4]', 12, [680 20 710 50]);
addSel(mdl, 'selCmd', '[1 9]', 12, [680 60 710 90]);
addSel(mdl, 'selSens', '[1 2 4 5]', 6, [680 400 710 430]);
addSel(mdl, 'selHdgErr', '6', 6, [680 440 710 460]);
addSel(mdl, 'selXY', '[1 2 3]', 5, [1060 200 1090 230]);
addSel(mdl, 'selGoal', '10', 12, [680 280 710 300]);
addSel(mdl, 'selCamLog', '[1 3 4 7]', 7, [1060 600 1090 630]);
add_block('simulink/Signal Attributes/Rate Transition', [mdl '/rtXY'], 'OutPortSampleTime', Ts, ...
    'Position', [1100 200 1130 230]);
add_block('simulink/Signal Routing/Mux', [mdl '/logMux'], 'Inputs', '8', 'Position', [1150 20 1160 720]);
% 段階⑥：高さとニクロムの通電 [h; nichrome1On; nichrome2On]
add_block('simulink/Signal Attributes/Rate Transition', [mdl '/rtH'], 'OutPortSampleTime', Ts, 'Position', [1060 250 1090 280]);
add_block('simulink/Signal Routing/Mux', [mdl '/fltMux'], 'Inputs', '2', 'Position', [1110 250 1115 310]);
add_line(mdl, 'Plant/2', 'rtH/1', 'autorouting', 'on');
add_line(mdl, 'rtH/1', 'fltMux/1');
add_line(mdl, 'FlightSoftware/2', 'fltMux/2', 'autorouting', 'on');
add_line(mdl, 'fltMux/1', 'logMux/8', 'autorouting', 'on');
add_block('simulink/Sinks/To Workspace', [mdl '/toWs'], 'VariableName', 'simraw', 'SaveFormat', 'Array', ...
    'Decimation', '10', 'SampleTime', Ts, 'Position', [1220 125 1300 155]);
add_line(mdl, 'FlightSoftware/1', 'selFsw/1');
add_line(mdl, 'FlightSoftware/1', 'selCmd/1');
add_line(mdl, 'Sensors/1', 'selSens/1', 'autorouting', 'on');
add_line(mdl, 'selFsw/1', 'logMux/1');
add_line(mdl, 'selSens/1', 'logMux/2', 'autorouting', 'on');
add_line(mdl, 'selCmd/1', 'logMux/3');
add_line(mdl, 'Sensors/1', 'selHdgErr/1', 'autorouting', 'on');
add_line(mdl, 'selHdgErr/1', 'logMux/4', 'autorouting', 'on');
add_line(mdl, 'Plant/1', 'selXY/1', 'autorouting', 'on');
add_line(mdl, 'selXY/1', 'rtXY/1');
add_line(mdl, 'rtXY/1', 'logMux/5');
add_line(mdl, 'FlightSoftware/1', 'selGoal/1', 'autorouting', 'on');
add_line(mdl, 'selGoal/1', 'logMux/6', 'autorouting', 'on');
add_line(mdl, 'Camera/1', 'selCamLog/1', 'autorouting', 'on');
add_line(mdl, 'selCamLog/1', 'logMux/7', 'autorouting', 'on');
add_line(mdl, 'logMux/1', 'toWs/1');

% 終了：goalMode 0 は phase が 5（GOAL_APPROACH）になったら、goalMode 1 は接触確定かタイムアウトで
addSel(mdl, 'selPhase', '[4 12]', 12, [680 330 710 360]);
mf = [mdl '/stopLogic'];
add_block('simulink/User-Defined Functions/MATLAB Function', mf, 'Position', [750 320 820 370]);
setScript(mf, strjoin({
 'function stop = stopLogic(u, goalMode)'
 '% u = [phase goalDone]'
 'stop = (goalMode == 0 && u(1) >= 5) || u(2) >= 1;'
 }, newline));
setPortSize(mf, 'u', '[2 1]');
add_block('simulink/Sources/Constant', [mdl '/goalModeC'], 'Value', 'goalMode', 'Position', [680 380 710 400]);
add_block('simulink/Sinks/Stop Simulation', [mdl '/stop'], 'Position', [850 330 880 360]);
add_line(mdl, 'FlightSoftware/1', 'selPhase/1', 'autorouting', 'on');
add_line(mdl, 'selPhase/1', 'stopLogic/1');
add_line(mdl, 'goalModeC/1', 'stopLogic/2');
add_line(mdl, 'stopLogic/1', 'stop/1');

save_system(mdl, f);
add_arliss_viz(mdl);      % 段階⑤：3D 表示（vizMode == 1 のときだけ動く。既定は切）
end

function newSubsystem(path, pos)
add_block('simulink/Ports & Subsystems/Subsystem', path, 'Position', pos);
delete_line(path, 'In1/1', 'Out1/1');
delete_block([path '/In1']);
delete_block([path '/Out1']);
end

function addSel(mdl, name, idx, width, pos)
add_block('simulink/Signal Routing/Selector', [mdl '/' name], 'IndexParamArray', {idx}, ...
    'InputPortWidth', num2str(width), 'Position', pos);
end

function setScript(blk, code)
cfg = get_param(blk, 'MATLABFunctionConfiguration');
cfg.FunctionScript = code;
end

function setPortSize(blk, name, sz)
% MATLAB Function の入出力サイズを明示（帰還ループでサイズ推定できないため）
ch = find(sfroot, '-isa', 'Stateflow.EMChart', 'Path', blk);
d = find(ch, '-isa', 'Stateflow.Data', 'Name', name);
d.Props.Array.Size = sz;
end
