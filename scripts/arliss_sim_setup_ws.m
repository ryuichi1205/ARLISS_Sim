function arliss_sim_setup_ws()
%ARLISS_SIM_SETUP_WS モデルが使うワークスペース変数を用意する
%  init, HdgT/HdgV（ログ heading をアンラップした約10 Hz の表）, X0, headingMode, gnssSeed
P = arliss_params();
if ~evalin('base', 'exist(''init'',''var'') && exist(''HdgT'',''var'')')
    S = load(fullfile(arliss_root(), 'data', 'flight1_run.mat'));
    G = S.L(1:9:end, :);                          % 約10 Hz に間引き
    [t, iu] = unique(G.timeMs);
    hu = rad2deg(unwrap(deg2rad(G.heading(iu)))); % 359→1 をつなげる（補間で180°を通らない）
    assignin('base', 'init', S.init);
    assignin('base', 'HdgT', t);
    assignin('base', 'HdgV', hu);
end
init = evalin('base', 'init');
% 初期位置（本番1回目の着地点。段階③では arliss_sim_input の start で差し替える）
assignin('base', 'X0', arliss_start_X0(init.lat0, init.lng0, init.psi0_deg, P));
if ~evalin('base', 'exist(''headingMode'',''var'')'), assignin('base', 'headingMode', 1); end
if ~evalin('base', 'exist(''gnssSeed'',''var'')'),    assignin('base', 'gnssSeed', 1); end
% 段階②：較正の組（0 off / 1 config / 2 debug600）、heading の組（1 debug / 2 flight1）、heading 乱数シード
if ~evalin('base', 'exist(''calibSet'',''var'')'), assignin('base', 'calibSet', 0); end
if ~evalin('base', 'exist(''hdgSet'',''var'')'),   assignin('base', 'hdgSet', 1); end
if ~evalin('base', 'exist(''hdgSeed'',''var'')'),  assignin('base', 'hdgSeed', 1); end
% 段階④：goalMode 0 = phase 5 に入ったら止める（段階①〜③と同じ）/ 1 = GOAL_APPROACH を走らせる
C = arliss_cam_params();
def = struct('goalMode', 0, 'coneXMode', 1, 'sweepMode', 1, 'startPhase', 3, ...
    'todStartH', 11 + 3/60 + (463 + 65*60 + 600 + 9)/3600, 'camDay0', datenum(C.date));
fn = fieldnames(def);
for i = 1:numel(fn)
    if ~evalin('base', sprintf('exist(''%s'',''var'')', fn{i})), assignin('base', fn{i}, def.(fn{i})); end
end
% 段階⑥：降下。flightMode 0 = 降下なし（既定。今までと同じ）/ 1 = 短縮 / 2 = 本番どおり。条件は arliss_flight_input で入れる
if ~evalin('base', 'exist(''flightMode'',''var'')'), assignin('base', 'flightMode', 0); end
if ~evalin('base', 'exist(''dropSet'',''var'')'),    assignin('base', 'dropSet', 1); end
if ~evalin('base', 'exist(''windSet'',''var'')'),    assignin('base', 'windSet', 1); end
assignin('base', 'H0', 0);                 % 開始の高さ [m]。X0 と同じく毎回既定に戻す（0 = 地面の上）
assignin('base', 'fswT0Ms', 0);            % フライトソフトの時計の進み [ms]
assignin('base', 'fswWaitStartMs', 0);     % WAIT に入った時刻 [ms]
% 段階⑤：3D 表示。vizMode 0 = 切（既定。挙動は段階④までと同じ）/ 1 = 3D 画面を動かす
if ~evalin('base', 'exist(''vizMode'',''var'')'), assignin('base', 'vizMode', 0); end
if ~evalin('base', 'exist(''vizCamMode'',''var'')'), assignin('base', 'vizCamMode', 0); end   % 視点。0 = 追いかける / 1 = 自由（開始点のそばから）/ 2 = 自由（ゴールのそばから）
V = arliss_viz_params();
assignin('base', 'vizTs', V.Ts);
assignin('base', 'vizTPre', V.tPre);
assignin('base', 'vizNDelay', V.nDelay);
end
