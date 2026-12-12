function gs = arliss_gnss_init()
%ARLISS_GNSS_INIT GNSS 模擬の内部状態
%#codegen
gs.lastFixMs = -1e9;   % まだ測位していない
gs.ex  = 0;  gs.ey  = 0;   % 誤差 [m]
gs.lat = 0;  gs.lng = 0;
end
