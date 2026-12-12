function in = arliss_sim_input(headingMode, gnssSeed, calibSet, hdgSet, hdgSeed, start, opt)
%ARLISS_SIM_INPUT ARLISS_Sim の実行条件
%  headingMode: 1 理想 / 2 本番ログ再生 / 3 heading モデル
%  calibSet   : 0 較正なし（既定）/ 1 config.h / 2 debug600
%  hdgSet     : 1 デバッグ並み（既定）/ 2 本番1回目並み
%  hdgSeed    : heading モデルの乱数シード（既定 1）
%  start      : 開始点 struct(lat, lng, psi0[真方位 deg])。省略時は本番1回目の着地点・向き
%  opt        : 段階④ struct（goalMode, coneXMode, sweepMode, startPhase, todStartH, camDay0, X0）。省略した項目は既定
if nargin < 3, calibSet = 0; end
if nargin < 4, hdgSet = 1; end
if nargin < 5, hdgSeed = 1; end
arliss_sim_setup_ws();
in = Simulink.SimulationInput('ARLISS_Sim');
in = in.setVariable('headingMode', headingMode);
in = in.setVariable('gnssSeed', gnssSeed);
in = in.setVariable('calibSet', calibSet);
in = in.setVariable('hdgSet', hdgSet);
in = in.setVariable('hdgSeed', hdgSeed);
if nargin >= 6 && ~isempty(start)
    in = in.setVariable('X0', arliss_start_X0(start.lat, start.lng, start.psi0, arliss_params()));
end
if nargin >= 7 && ~isempty(opt)
    fn = fieldnames(opt);
    for i = 1:numel(fn)
        in = in.setVariable(fn{i}, opt.(fn{i}));
    end
end
in = in.setPostSimFcn(@arliss_postsim);
end
