function P = arliss_params_flight(P, flightMode)
%ARLISS_PARAMS_FLIGHT 降下つきの実行での時間切れの値（段階⑥）
%  flightMode 0（降下なし）・2（本番どおり）：config.h の値のまま
%  flightMode 1（短縮）：着地後の待ちを短くする。WAIT は 520 秒、DESCENT は 10 秒。本番の設定ではない
%    520 秒は、本番 2 回の降下（開始点から 445 秒・425 秒）が終わってから少し待つ値
%#codegen
if round(flightMode) == 1
    P.WAIT_FORCE_EXIT_MS       = 520000;
    P.LANDING_FORCE_TIMEOUT_MS = 10000;
end
end
