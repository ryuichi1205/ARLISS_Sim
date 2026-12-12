function R = fit_descent()
%FIT_DESCENT 取り出したログ（data/descent_logs.mat）から、落ちる速さ v0 と風の表を決めて src/descent/arliss_descent_params.m を書き出す
%  v0   ：地面の高さでの落ちる速さ。「開始点 → 着地」の時間がログと合うように二分法で決める（合わせるのはこの 1 つだけ）
%  風の表：高さ 100 m ごと。その高さ ±50 m にいた間の、GNSS の位置の動く速さ（東・北。直線を当てはめた傾き）
%          5 点に満たない高さ（開始点より上など）は、いちばん近い高さの値を使う
%  R(k).v0, altErrMax（高度の最大のずれ [m]）, tErrMax（その時刻）, landErr（風の表で降りたときの着地点のずれ [m]）
S = load(fullfile(arliss_root, 'data', 'descent_logs.mat')); D = S.D; P = arliss_params();
groundAlt = 1190; hGrid = (0:100:2600)';
for k = 1:2
    d = D(k); air = d.t <= d.tLand;
    X = zeros(numel(d.t), 2);
    for i = 1:numel(d.t), x = arliss_start_X0(d.lat(i), d.lng(i), 0, P); X(i, :) = x(1:2)'; end
    vE = nan(size(hGrid)); vN = vE;
    for j = 1:numel(hGrid)
        m = air & abs(d.h - hGrid(j)) < 50;
        if nnz(m) >= 5
            pe = polyfit(d.t(m), X(m, 1), 1); pn = polyfit(d.t(m), X(m, 2), 1);
            vE(j) = pe(1); vN(j) = pn(1);
        end
    end
    ok = find(~isnan(vE));
    for j = find(isnan(vE))', [~, q] = min(abs(ok - j)); vE(j) = vE(ok(q)); vN(j) = vN(ok(q)); end
    W(k).vE = vE; W(k).vN = vN; %#ok<AGROW>
    Ds = struct('v0', 5, 'groundAlt', groundAlt, 'windH', hGrid, 'windE', vE, 'windN', vN);
    lo = 3; hi = 9;
    for it = 1:40
        Ds.v0 = (lo + hi)/2;
        if fallTime(Ds, d.h0) > d.tLand, lo = Ds.v0; else, hi = Ds.v0; end
    end
    Ds.v0 = (lo + hi)/2;
    [~, t, y] = fallTime(Ds, d.h0);
    e = interp1(t, y(:, 3), d.t(air), 'linear', 0) - d.h(air); [~, im] = max(abs(e)); ta = d.t(air);
    x0 = arliss_start_X0(d.lat0, d.lng0, 0, P); xl = arliss_start_X0(d.latLand, d.lngLand, 0, P);
    R(k).v0 = Ds.v0; R(k).altErrMax = e(im); R(k).tErrMax = ta(im); %#ok<AGROW>
    R(k).landErr = hypot(x0(1) + y(end, 1) - xl(1), x0(2) + y(end, 2) - xl(2));
    fprintf('%d 回目：v0 %.3f m/s、高度の最大のずれ %+.0f m（開始点から %.0f 秒）、風の表で降りた着地点のずれ %.0f m\n', ...
        k, R(k).v0, R(k).altErrMax, R(k).tErrMax, R(k).landErr);
end
% ---- 書き出し
L = {
 'function DP = arliss_descent_params()'
 '%ARLISS_DESCENT_PARAMS 降下の定数（段階⑥）。scripts/fit_descent.m が書き出す。手で直さない'
 '%  開始点（頂点のあと GNSS が戻った最初の点）。列 1 = 本番 1 回目、列 2 = 本番 2 回目'
 '%            lat0, lng0 [deg] / h0 地面からの高さ [m]（気圧高度）/ v0 地面の高さでの落ちる速さ [m/s]'
 '%            t0s 開始点の時刻（電源投入から [s]）/ bootMs WAIT に入った時刻 [ms]（ログの最初の行）'
 '%  windE, windN：高さ windH [m] での横の速さ [m/s]（列 1・2 は同じく 1 回目・2 回目。ログの GNSS の動き。風の再生であって予測ではない）'
 '%#codegen'
 sprintf('DP.groundAlt = %d;       %% 地面の標高 [m]（着地点の GNSS 高度）', groundAlt)
 sprintf('DP.windH = %s;', mat2str(hGrid))
 };
% コード生成のため、構造体の配列にせず、列 = 1 回目・2 回目 の行列で書く
L{end+1} = sprintf('DP.lat0 = [%.6f %.6f];', D(1).lat0, D(2).lat0);
L{end+1} = sprintf('DP.lng0 = [%.6f %.6f];', D(1).lng0, D(2).lng0);
L{end+1} = sprintf('DP.h0 = [%.1f %.1f];', D(1).h0, D(2).h0);
L{end+1} = sprintf('DP.v0 = [%.3f %.3f];', R(1).v0, R(2).v0);
L{end+1} = sprintf('DP.t0s = [%.1f %.1f];', D(1).t0s, D(2).t0s);
L{end+1} = sprintf('DP.bootMs = [%.0f %.0f];', 1000*D(1).bootS, 1000*D(2).bootS);
L{end+1} = sprintf('DP.windE = %s;', mat2str([W(1).vE W(2).vE], 4));
L{end+1} = sprintf('DP.windN = %s;', mat2str([W(1).vN W(2).vN], 4));
L{end+1} = 'end';
fid = fopen(fullfile(arliss_root, 'src', 'descent', 'arliss_descent_params.m'), 'w', 'n', 'UTF-8');
fprintf(fid, '%s\n', L{:}); fclose(fid);
clear arliss_descent_params
end

function [T, t, y] = fallTime(Ds, h0)
% 0.05 秒刻みで着地まで足し込む。y = [東 北 高さ]（開始点を 0 とする）
dt = 0.05; n = 20000; t = zeros(n, 1); y = zeros(n, 3); y(1, 3) = h0; k = 1;
while y(k, 3) > 0
    d = arliss_descent_deriv(y(k, 3), Ds);
    y(k + 1, :) = y(k, :) + d' * dt; t(k + 1) = t(k) + dt; k = k + 1;
end
t = t(1:k); y = y(1:k, :); T = t(end);
end
