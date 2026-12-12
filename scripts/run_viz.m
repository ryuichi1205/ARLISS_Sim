function out = run_viz(kind, flightMode, dropSet, windSet)
%RUN_VIZ 3D 画面つきでシミュレーションを動かす（段階⑤）
%  run_viz('full')  降下（演出）→ 着地 → 走行 → ゴール接触まで全部。シミュレーションの中で約 78 分。この PC では実時間で約 26 分だった
%  run_viz('goal')  ゴールの 3 m 手前から（確認用。1〜2 分）。降下の演出はコーンのすぐそばに降りる形になる
%  run_viz('flight')        段階⑥：放出 → 降下 → 着地 → 展開 → 走行 → ゴール接触。降下も計算（着地後の待ちは短縮）
%  run_viz('flight', 2)     同じく、本番どおりの時計とタイマー（降下 約 7.5 分 ＋ 待ち 約 74 分 ＋ 走行）
%  run_viz('flight', fm, dropSet, windSet)  開始点（1・2）と風（1・2・3）を選ぶ
%  視点：先に vizCamMode = 1;（開始点のそばから）か 2;（ゴールのそばから）としておくと、画面をマウスと W・A・S・D キーで自由に動かせる（機体は追わない）。0 = 追いかける（既定）
%  終わったら vizMode を 0 に戻す（テストやまとめ実行が 3D を起動しないように）
%  実行ボタンで動かしたいときは、コマンドウィンドウで vizMode = 1; goalMode = 1; としてからモデルの実行ボタンを押す
if nargin < 1, kind = 'full'; end
arliss_sim_setup_ws();
mdl = 'ARLISS_Sim';
if ~bdIsLoaded(mdl), load_system(fullfile(arliss_root, [mdl '.slx'])); end
in = Simulink.SimulationInput(mdl);
in = in.setVariable('goalMode', 1);
switch kind
    case 'full'
    case 'flight'
        if nargin < 2 || isempty(flightMode), flightMode = 1; end
        if nargin < 3, dropSet = 1; end
        if nargin < 4, windSet = 1; end
        in = arliss_flight_input(in, flightMode, dropSet, windSet);
        in = in.setVariable('vizNDelay', 0);       % 降下も計算なので、演出を流すための遅れは要らない
        in = in.setVariable('vizTPre', 0.1);       % 停止の遅れ（0 だと Transport Delay が警告を出すので 1 コマぶん）
    case 'goal'
        phi = 200;                                    % コーンから見た機体の方角の逆（真方位）
        in = in.setVariable('X0', [-3*sind(phi); -3*cosd(phi); mod(phi, 360); 0; 0]);
        in = in.setVariable('startPhase', 5);
        in = in.setVariable('todStartH', 12);
    otherwise
        error('arliss:viz:kind', 'kind は ''full''・''goal''・''flight''');
end
x0 = evalin('base', 'X0'); h0 = 0;                    % 視点の設定（vizCamMode 1・2 = 自由に動かせる。機体は追わない）
for k = 1:numel(in.Variables)
    if strcmp(in.Variables(k).Name, 'X0'), x0 = in.Variables(k).Value; end
    if strcmp(in.Variables(k).Name, 'H0'), h0 = in.Variables(k).Value; end
end
in = arliss_viz_cam_input(in, evalin('base', 'vizCamMode'), x0, h0);
in = in.setPostSimFcn(@arliss_postsim);
assignin('base', 'vizMode', 1);                       % バリアントの切り替えはベースの変数で行う
c = onCleanup(@() assignin('base', 'vizMode', 0));
out = sim(in);
end
