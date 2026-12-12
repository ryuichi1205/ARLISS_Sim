function hs = arliss_hdg_init()
%ARLISS_HDG_INIT heading モデルの内部状態（最初のステップで引き直す）
%#codegen
hs = struct('drawn', false, 'b0', 0, 'd', 0, 'tSince', 0, 'jumpOn', false, 'A', 0);
end
