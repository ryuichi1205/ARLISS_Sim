function v = arliss_wind_base(hourLocal, LP)
%ARLISS_WIND_BASE 打ち上げ時刻（現地 [h]）での基準風速 [m/s]。区分線形、範囲外は端の値（外挿しない）
h = min(max(hourLocal, LP.hourKnots(1)), LP.hourKnots(end));
v = interp1(LP.hourKnots, LP.speedKnots, h, 'linear');
end
