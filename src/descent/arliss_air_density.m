function r = arliss_air_density(altMSL)
%ARLISS_AIR_DENSITY 標準大気の空気の濃さ（海面を 1 とした比）。altMSL：海面からの高さ [m]（対流圏の式。11 km まで）
%#codegen
r = (1 - 2.25577e-5 * altMSL) .^ 4.25588;
end
