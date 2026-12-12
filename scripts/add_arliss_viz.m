function add_arliss_viz(mdl)
%ADD_ARLISS_VIZ ARLISS_Sim に 3D 表示（Viz）を足す。何度呼んでもよい（作り直す）
%  足すもの：
%    Viz      バリアント。vizMode == 1 のときだけ 3D 画面を動かす。vizMode == 0（既定）では何もしない
%    vizStop  バリアント。vizMode == 1 のときだけ、停止を vizTPre 秒遅らせる（3D が最後まで描けるように）
%  本体（FlightSoftware・Sensors・Plant・Camera）には触らない。3D は「vizTPre 秒前の状態」を描く
%  変数 vizMode, vizTs, vizNDelay, vizTPre は arliss_sim_setup_ws が用意する
if nargin < 1, mdl = 'ARLISS_Sim'; end
arliss_sim_setup_ws();                      % vizTs などが無いと、3D ブロックの入力の口が作られない
if ~bdIsLoaded(mdl), load_system(fullfile(arliss_root, [mdl '.slx'])); end
load_system('sim3dlib');

% ---- 前に足したものを外す
for n = {'Viz', 'vizStop', 'selViz'}   % fltMux（段階⑥）は build_arliss_sim が作る。ここでは Viz への線だけ張る
    b = [mdl '/' n{1}];
    if getSimulinkBlockHandle(b) > 0
        ph = get_param(b, 'PortHandles'); h = [ph.Inport ph.Outport];
        for k = 1:numel(h), l = get_param(h(k), 'Line'); if l > 0, delete_line(l); end, end
        delete_block(b);
    end
end
ph = get_param([mdl '/stop'], 'PortHandles'); l = get_param(ph.Inport, 'Line'); if l > 0, delete_line(l); end

% ---- 停止を遅らせる（vizMode == 1 のときだけ）
vs = [mdl '/vizStop'];
newVariant(vs, [835 425 905 465], {'in'}, {'out'});
add_block('simulink/Ports & Subsystems/Subsystem', [vs '/Off'], 'Position', [150 30 250 70], 'VariantControl', 'vizMode == 0');
rename(vs, 'Off', {'in'}, {'out'});
on = [vs '/On'];
add_block('simulink/Ports & Subsystems/Subsystem', on, 'Position', [150 110 250 150], 'VariantControl', 'vizMode == 1');
rename(vs, 'On', {'in'}, {'out'});
delete_line(on, 'in/1', 'out/1');
add_block('simulink/Signal Attributes/Data Type Conversion', [on '/dbl'], 'OutDataTypeStr', 'double', 'Position', [100 30 150 60]);
add_block('simulink/Continuous/Transport Delay', [on '/wait'], 'DelayTime', 'vizTPre', 'InitialOutput', '0', ...
    'BufferSize', '200000', 'Position', [190 30 230 60]);
add_block('simulink/Logic and Bit Operations/Compare To Constant', [on '/isStop'], 'relop', '>', 'const', '0.5', ...
    'Position', [270 30 310 60]);
add_line(on, 'in/1', 'dbl/1'); add_line(on, 'dbl/1', 'wait/1'); add_line(on, 'wait/1', 'isStop/1'); add_line(on, 'isStop/1', 'out/1');
add_line(mdl, 'stopLogic/1', 'vizStop/1', 'autorouting', 'on');
add_line(mdl, 'vizStop/1', 'stop/1', 'autorouting', 'on');
set_param([mdl '/stop'], 'Position', [935 430 965 460]);

% ---- Viz
vz = [mdl '/Viz'];
newVariant(vz, [1220 700 1320 850], {'x', 'fsw', 'cam', 'sens', 'flt'}, {});
off = [vz '/Off'];
add_block('simulink/Ports & Subsystems/Subsystem', off, 'Position', [200 30 300 130], 'VariantControl', 'vizMode == 0');
clearSub(off);
names = {'x', 'fsw', 'cam', 'sens', 'flt'};
for k = 1:5
    add_block('simulink/Sources/In1', [off '/' names{k}], 'Position', [30 30+50*k 60 44+50*k]);
    add_block('simulink/Sinks/Terminator', [off '/t' num2str(k)], 'Position', [120 27+50*k 140 47+50*k]);
    add_line(off, [names{k} '/1'], ['t' num2str(k) '/1']);
end
on = [vz '/On'];
add_block('simulink/Ports & Subsystems/Subsystem', on, 'Position', [200 180 300 280], 'VariantControl', 'vizMode == 1');
clearSub(on);
buildOn(on);

add_block('simulink/Signal Routing/Selector', [mdl '/selViz'], 'IndexParamArray', {'[4 10]'}, ...
    'InputPortWidth', '12', 'Position', [1060 735 1090 765]);
add_line(mdl, 'FlightSoftware/1', 'selViz/1', 'autorouting', 'on');
add_line(mdl, 'Plant/1', 'Viz/1', 'autorouting', 'on');
add_line(mdl, 'selViz/1', 'Viz/2', 'autorouting', 'on');
add_line(mdl, 'selCamLog/1', 'Viz/3', 'autorouting', 'on');
add_line(mdl, 'selSens/1', 'Viz/4', 'autorouting', 'on');
add_line(mdl, 'fltMux/1', 'Viz/5', 'autorouting', 'on');      % 段階⑥：[高さ nichrome1On nichrome2On]     % [lat lng heading gyroZ]（GNSS の測位値を地図に描く）
save_system(mdl);
end

% ======================================================================
function buildOn(on)
% vizMode == 1 の中身：0.1 s に落とす → vizNDelay コマ遅らせる → arliss_viz_step → 3D のアクター
w = [5 2 4 4 3]; names = {'x', 'fsw', 'cam', 'sens', 'flt'};
add_block('simulink/Signal Routing/Mux', [on '/mux'], 'Inputs', '5', 'Position', [230 30 235 310]);
for k = 1:5
    add_block('simulink/Sources/In1', [on '/' names{k}], 'Position', [30 43+55*(k-1) 60 57+55*(k-1)], 'PortDimensions', num2str(w(k)));
    add_block('simulink/Signal Attributes/Rate Transition', [on '/rt' num2str(k)], 'OutPortSampleTime', 'vizTs', ...
        'Integrity', 'on', 'Deterministic', 'off', 'Position', [110 35+55*(k-1) 150 65+55*(k-1)]);
    add_line(on, [names{k} '/1'], ['rt' num2str(k) '/1']);
    add_line(on, ['rt' num2str(k) '/1'], ['mux/' num2str(k)]);
end
add_block('simulink/Discrete/Delay', [on '/late'], 'DelayLength', 'vizNDelay', 'InitialCondition', '0', ...
    'Position', [270 95 320 125]);
add_line(on, 'mux/1', 'late/1');
add_block('simulink/Sources/Digital Clock', [on '/clk'], 'SampleTime', 'vizTs', 'Position', [270 30 320 50]);
add_block('simulink/Sources/Constant', [on '/x0'], 'Value', 'X0(:)', 'SampleTime', 'vizTs', 'Position', [270 170 320 190]);
add_block('simulink/Sources/Constant', [on '/tod'], 'Value', 'todStartH', 'SampleTime', 'vizTs', 'Position', [270 215 320 235]);
mf = [on '/viz_step'];
add_block('simulink/User-Defined Functions/MATLAB Function', mf, 'Position', [380 30 520 240]);
cfg = get_param(mf, 'MATLABFunctionConfiguration');
cfg.FunctionScript = strjoin({
 'function u = viz_step(tv, d, x0, tod, fm)'
 '% d = [機体の状態 5 | phase goalState | 赤% coneX aec 接触 | lat lng heading gyroZ | 高さ nichrome1On nichrome2On]（vizTPre 秒前のもの。降下つきでは遅れ 0）'
 '% u = 3D の各アクターの位置・向き・拡大率（1×51。並びは arliss_viz_step を参照）'
 'coder.extrinsic(''arliss_viz_step'');'
 '% 並び：1-5 機体、6-7 phase・goalState、8-11 カメラ、12-15 センサー（緯度 経度 方位 ジャイロ）、16-18 高さ・ニクロム 2 本'
 'u = zeros(1, 51);'
 'u = arliss_viz_step(tv, d(1:5), x0, d(6), d(7), d(8:11), tod, d(12:13), d(16:18), fm);'
 }, newline);
add_line(on, 'clk/1', 'viz_step/1'); add_line(on, 'late/1', 'viz_step/2');
add_line(on, 'x0/1', 'viz_step/3'); add_line(on, 'tod/1', 'viz_step/4');
add_block('simulink/Sources/Constant', [on '/fm'], 'Value', 'flightMode', 'SampleTime', 'vizTs', 'Position', [270 260 320 280]);
add_line(on, 'fm/1', 'viz_step/5');
add_block('simulink/Signal Routing/Demux', [on '/split'], 'Outputs', mat2str(3*ones(1, 17)), 'Position', [570 20 575 700]);
add_line(on, 'viz_step/1', 'split/1');

% 3D の世界と、動かすアクター
add_block('sim3dlib/Simulation 3D Scene Configuration', [on '/Scene Configuration'], 'Position', [380 760 560 840]);
sc = [on '/Scene Configuration'];
set_param(sc, 'SceneDesc', 'Empty scene', 'Ts', 'vizTs');
add_block('sim3dlib/Simulation 3D Actor', [on '/Scene'], 'Position', [680 20 860 620]);
set_param([on '/Scene'], 'ActorName', 'ArlissScene', 'SampleTime', 'vizTs', ...
    'InitScriptText', 'arliss_viz_build(World, Actor);', ...
    'InputsText', strjoin({'Rover.Translation', 'Rover.Rotation', 'WheelL.Rotation', 'WheelR.Rotation', ...
        'Chute.Translation', 'Chute.Rotation', 'Chute.Scale', 'Lines.Translation', 'Lines.Rotation', 'Lines.Scale', ...
        'Env.Translation', 'Env.Rotation', 'Env.Scale', 'Stabi.Scale', 'Ground.Translation'}, newline));
add_block('sim3dlib/Simulation 3D Actor', [on '/CamRig'], 'Position', [680 640 860 700]);
set_param([on '/CamRig'], 'ActorName', 'CamRig', 'SampleTime', 'vizTs', ...
    'InitScriptText', 'Actor.CoordinateSystem = ''MATLAB'';', ...
    'InputsText', strjoin({'CamRig.Translation', 'CamRig.Rotation'}, newline));
for k = 1:15, add_line(on, ['split/' num2str(k)], ['Scene/' num2str(k)], 'autorouting', 'on'); end
add_line(on, 'split/16', 'CamRig/1', 'autorouting', 'on');
add_line(on, 'split/17', 'CamRig/2', 'autorouting', 'on');
% 画面の視点を CamRig に付ける（位置・向きは arliss_viz_pose が決める）
% 視点の付け先の一覧は、ダイアログを開いたときにしか更新されない。ここで一覧に足してから選ぶ
set_param(sc, 'vehTagList', '{''ArlissScene'';''CamRig'';''Custom'';''Scene Origin''}');
try                                              % 一覧が更新されない場合の保険（リンク付きブロックでは失敗することがある）
    mk = Simulink.Mask.get(sc); p = mk.getParameter('vehTag');
    if ~any(strcmp(p.TypeOptions, 'CamRig')), p.TypeOptions = {'ArlissScene', 'CamRig', 'Custom', 'Scene Origin'}; end
catch
end
set_param(sc, 'vehTag', 'CamRig', 'AttachedCameraRelativeTranslation', '[0 0 0]', 'AttachedCameraRelativeRotation', '[0 0 0]');
end

function newVariant(path, pos, ins, outs)
add_block('simulink/Ports & Subsystems/Variant Subsystem', path, 'Position', pos);
c = find_system(path, 'SearchDepth', 1, 'MatchFilter', @Simulink.match.allVariants, 'Type', 'Block');
for k = 2:numel(c), delete_block(c{k}); end
for k = 1:numel(ins),  add_block('simulink/Sources/In1', [path '/' ins{k}],  'Position', [30 30+50*k 60 44+50*k]); end
for k = 1:numel(outs), add_block('simulink/Sinks/Out1',  [path '/' outs{k}], 'Position', [400 30+50*k 430 44+50*k]); end
end

function rename(vs, choice, ins, outs)
% 選択肢（In1 → Out1 の素通しサブシステム）のポート名を付け直す（バリアントの口とは、名前が同じなら自動でつながる）
p = [vs '/' choice];
set_param([p '/In1'], 'Name', ins{1}); set_param([p '/Out1'], 'Name', outs{1});
end

function clearSub(p)
delete_line(p, 'In1/1', 'Out1/1'); delete_block([p '/In1']); delete_block([p '/Out1']);
end
