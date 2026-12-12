function P = arliss_params_set(P, calibId, hdgId)
%ARLISS_PARAMS_SET 較正シーケンスの組と heading モデルの組を選ぶ（P.calib, P.hdg を差し替える）
%  calibId: 0 = off（本番1回目）, 1 = config（現在の config.h）, 2 = debug600（デバッグ走行1の間隔）
%  hdgId  : 1 = debug（デバッグ走行並みの跳び 5 回/分）, 2 = flight1（本番1回目並み 105 回/分）
%  どの ID でもフィールドの形は同じ（codegen のため）
%#codegen

[P.calib, P.hdg] = arliss_param_sets(calibId, hdgId);
end
