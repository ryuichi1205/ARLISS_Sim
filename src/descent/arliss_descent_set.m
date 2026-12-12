function Ds = arliss_descent_set(dropSet, windSet, hourLocal)
%ARLISS_DESCENT_SET 降下 1 回ぶんの設定
%  dropSet ：開始点と落ちる速さ。1 = 本番 1 回目、2 = 本番 2 回目（頂点のあと GNSS が戻った最初の点）
%  windSet ：風。1 = 1 回目のログ、2 = 2 回目のログ（どちらもログの再生）、3 = 段階③の風（時刻で決まる速さ、高さによらず一定）
%  hourLocal：現地時刻 [h]（windSet 3 のときだけ使う）
%  Ds.lat0, lng0 [deg] / h0 [m] / v0 [m/s] / t0s 開始点の時刻（電源投入から [s]）/ bootMs WAIT に入った時刻 [ms]
%  Ds.groundAlt 地面の標高 [m] / windH [m], windE, windN [m/s]（高さ等間隔の表。3 通りとも同じ長さ）
%#codegen
DP = arliss_descent_params();
kd = min(max(round(dropSet), 1), 2);
Ds.lat0 = DP.lat0(kd); Ds.lng0 = DP.lng0(kd); Ds.h0 = DP.h0(kd);
Ds.v0 = DP.v0(kd); Ds.t0s = DP.t0s(kd); Ds.bootMs = DP.bootMs(kd);
Ds.groundAlt = DP.groundAlt;
Ds.windH = DP.windH;
if round(windSet) == 3
    LP = arliss_landing_params();
    v = arliss_wind_base(hourLocal, LP);
    Ds.windE = v * sind(LP.windToDeg0) * ones(size(DP.windH));
    Ds.windN = v * cosd(LP.windToDeg0) * ones(size(DP.windH));
else
    kw = min(max(round(windSet), 1), 2);
    Ds.windE = DP.windE(:, kw); Ds.windN = DP.windN(:, kw);
end
end
