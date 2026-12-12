function in = arliss_flight_input(in, flightMode, dropSet, windSet, psi0, h0)
%ARLISS_FLIGHT_INPUT 降下から始める実行の条件（段階⑥）
%  flightMode：1 = 短縮（着地後の待ちを短くする。本番の設定ではない）/ 2 = 本番どおりの時計とタイマー
%  dropSet   ：開始点（1 = 本番 1 回目、2 = 2 回目。頂点のあと GNSS が戻った最初の点）
%  windSet   ：風（1 = 1 回目のログ、2 = 2 回目のログ、3 = 段階③の風）
%  psi0      ：着地時の向き [真方位 deg]。計算では決まらないので与える。省略時は本番 1 回目の値（init.psi0_deg）
%  h0        ：開始の高さ [m]。省略時は dropSet の値（確認用に低くできる）
%  時刻は 11:03 開始（1 回目の値。2 回目の時刻は分かっていないので同じにしている）
if nargin < 3 || isempty(dropSet), dropSet = 1; end
if nargin < 4 || isempty(windSet), windSet = 1; end
if nargin < 5 || isempty(psi0)
    if ~evalin('base', 'exist(''init'',''var'')'), arliss_sim_setup_ws(); end
    psi0 = evalin('base', 'init.psi0_deg');
end
tod = 11 + 3/60;
Ds = arliss_descent_set(dropSet, windSet, tod);
if nargin < 6 || isempty(h0), h0 = Ds.h0; end
P = arliss_params();
in = in.setVariable('flightMode', flightMode);
in = in.setVariable('dropSet', dropSet);
in = in.setVariable('windSet', windSet);
in = in.setVariable('X0', arliss_start_X0(Ds.lat0, Ds.lng0, psi0, P));
in = in.setVariable('H0', h0);
in = in.setVariable('startPhase', 0);
in = in.setVariable('todStartH', tod);
if flightMode == 2
    in = in.setVariable('fswT0Ms', round(1000 * Ds.t0s));      % 時計は電源投入からの時刻
    in = in.setVariable('fswWaitStartMs', Ds.bootMs);          % WAIT に入った時刻（ログの最初の行）
else
    in = in.setVariable('fswT0Ms', 0);
    in = in.setVariable('fswWaitStartMs', 0);
    Q = arliss_params_flight(P, 1);
    h = h0; t = 0;                                            % 落ちきる時間の見込み
    while h > 0, d = arliss_descent_deriv(h, Ds); h = h + d(3) * 0.5; t = t + 0.5; end
    if 1000 * t > Q.WAIT_FORCE_EXIT_MS
        warning('arliss:flight:stillAirborne', ...
            '短縮の設定では WAIT が %.0f 秒で終わりますが、落ちきるのに約 %.0f 秒かかります。空中でニクロム線に通電することになります', ...
            Q.WAIT_FORCE_EXIT_MS / 1000, t);
    end
end
end
