function D = extract_descent(logDir)
%EXTRACT_DESCENT 本番ログ 2 本（打ち上げ 1 回目・2 回目）から降下の区間を取り出して data/descent_logs.mat に残す
%  D(k).t      開始点からの時間 [s]（1 秒ごと。着地の 60 秒あとまで）
%  D(k).h      地面からの高さ [m]（気圧高度 altitude − 着地後の平均）
%  D(k).hGnss  同じく GNSS 高度から / D(k).lat, D(k).lng
%  D(k).t0s    開始点の時刻（電源を入れてからの秒）/ D(k).tLand 開始点から着地までの時間 [s]
%  D(k).lat0, lng0, h0  開始点 / D(k).latLand, lngLand 着地点 / D(k).groundGnss 着地点の GNSS 高度 [m]
%  D(k).tPhase    phase 1・2・3 に入った時刻 [s] / D(k).tNichrome [1 本目 ON, 1 本目 OFF, 2 本目 OFF] の時刻 [s]
%  D(k).bootS     ログの最初の行の時刻 [s]
%  開始点：頂点のあと、衛星が見えていて、GNSS 高度と気圧高度の差が 150 m 以内になった最初の点
%          （ロケットで上がっている間は測位が切れている。戻った直後は古い値が残っていることがある）
%  着地  ：頂点のあと、高さが 1 m 未満になった最初の点
if nargin < 1, logDir = fullfile(getenv('USERPROFILE'), 'Downloads', '本番ログ-20261207T154459Z-1-001', '本番ログ'); end
files = {'1回目の打ち上げ.CSV', '2回目の打ち上げ.CSV'};
vars = {'timeMs', 'phase', 'lat', 'lng', 'satellites', 'altitude', 'nichrome1On', 'nichrome2On', 'gnssAltitude'};
for k = 1:2
    ds = tabularTextDatastore(fullfile(logDir, files{k}), 'SelectedVariableNames', vars);
    ds.SelectedFormats = repmat({'%f'}, 1, numel(vars));
    ds.ReadSize = 200000;
    S = zeros(0, 6); lastSec = -1; ev = zeros(0, 4); prev = [NaN NaN NaN]; boot = NaN;
    while hasdata(ds)
        T = read(ds); T = T(~isnan(T.timeMs) & ~isnan(T.altitude), :);
        if isempty(T), continue; end
        if isnan(boot), boot = T.timeMs(1) / 1000; end
        f = [T.phase T.nichrome1On T.nichrome2On];                    % 切り替わりは全部の行で見る
        A = [prev; f];
        ch = find(any(A(2:end, :) ~= A(1:end-1, :) & ~isnan(A(1:end-1, :)), 2));
        ev = [ev; T.timeMs(ch) / 1000, f(ch, :)]; %#ok<AGROW>
        prev = f(end, :);
        sec = floor(T.timeMs / 1000); i = find(diff([lastSec; sec]) > 0);  % 1 秒に 1 行
        S = [S; T.timeMs(i) / 1000, T.altitude(i), T.gnssAltitude(i), T.lat(i), T.lng(i), T.satellites(i)]; %#ok<AGROW>
        lastSec = sec(end);
    end
    t = S(:, 1); alt = S(:, 2);
    [~, ip] = max(alt);
    i = ip; while ~(abs(alt(i + 20) - alt(i)) < 1 && abs(alt(i + 5) - alt(i)) < 0.5), i = i + 1; end   % 止まった所
    ground = mean(alt(i + 10:i + 30)); gGround = mean(S(i + 10:i + 30, 3));
    h = alt - ground; hG = S(:, 3) - gGround;
    iL = ip - 1 + find(h(ip:end) < 1, 1);
    moving = [abs(diff(S(:, 4))) > 0; false];
    i0 = ip - 1 + find(S(ip:end, 6) > 0 & abs(hG(ip:end) - h(ip:end)) < 150 & moving(ip:end), 1);
    r = i0:iL + 60;
    d.t = t(r) - t(i0); d.h = h(r); d.hGnss = hG(r); d.lat = S(r, 4); d.lng = S(r, 5);
    d.t0s = t(i0); d.tLand = t(iL) - t(i0);
    d.lat0 = S(i0, 4); d.lng0 = S(i0, 5); d.h0 = h(i0);
    d.latLand = S(iL, 4); d.lngLand = S(iL, 5); d.groundGnss = gGround; d.groundBaro = ground;
    d.tApogee = t(ip); d.hApogee = h(ip);
    d.tPhase = arrayfun(@(p) ev(find(ev(:, 2) == p, 1), 1), 1:3);
    n1on = ev(find(ev(:, 3) == 1, 1), 1); n2on = ev(find(ev(:, 4) == 1, 1), 1);
    n2off = ev(find(ev(:, 1) > n2on & ev(:, 4) == 0, 1), 1);
    d.tNichrome = [n1on n2on n2off];
    d.bootS = boot;
    D(k) = d; %#ok<AGROW>
    fprintf('%d 回目：開始点 %.0f s 高さ %.0f m (%.6f, %.6f)／着地まで %.0f s (%.6f, %.6f)／phase %s／ニクロム %s\n', ...
        k, d.t0s, d.h0, d.lat0, d.lng0, d.tLand, d.latLand, d.lngLand, mat2str(d.tPhase, 6), mat2str(d.tNichrome, 6));
end
save(fullfile(arliss_root, 'data', 'descent_logs.mat'), 'D');
end
