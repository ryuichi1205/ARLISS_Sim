function T = analyze_flight1_turns()
%ANALYZE_FLIGHT1_TURNS 本番1回目 GNSS_RUN で、同じ指令が2秒以上続いた区間の速度と角速度
%  速度: 区間内の GNSS 測位（値が変わった点）の最初と最後から [m/s]
%  角速度: 区間の中央1秒の gyroZ の中央値 [deg/s]
S = load(fullfile(arliss_root(),'data','flight1_run.mat'));
G = S.L(S.L.phase == 4, :);
c = G.motorCmd; t = G.timeMs;
edges = [1; find(diff(c) ~= 0) + 1; numel(c) + 1];
rows = zeros(0,4);   % cmd, dur_s, v, yaw
for k = 1:numel(edges)-1
    a = edges(k); b = edges(k+1) - 1;
    dur = (t(b) - t(a)) / 1000;
    if dur < 2 || c(a) == 0, continue; end
    seg = G(a:b, :);
    fix = [true; diff(seg.lat) ~= 0 | diff(seg.lng) ~= 0];
    f = seg(fix, :);
    v = NaN;
    if height(f) >= 2
        d = arliss_distanceM(f.lat(1), f.lng(1), f.lat(end), f.lng(end));
        v = d / ((f.timeMs(end) - f.timeMs(1)) / 1000);
    end
    tm = (t(a) + t(b)) / 2;
    mid = seg.timeMs >= tm - 500 & seg.timeMs <= tm + 500;
    rows(end+1, :) = [c(a), dur, v, median(seg.gyroZ(mid))]; %#ok<AGROW>
end
names = {'FORWARD','LEFT','RIGHT'}; ids = [1 3 4];
T = table('Size',[3 5],'VariableTypes',{'string','double','double','double','double'}, ...
    'VariableNames',{'cmd','nSeg','v_median','yaw_median','yaw_abs_median'});
for j = 1:3
    r = rows(rows(:,1) == ids(j), :);
    T(j,:) = {names{j}, size(r,1), median(r(:,3),'omitnan'), median(r(:,4)), median(abs(r(:,4)))};
end
disp(T);
end
