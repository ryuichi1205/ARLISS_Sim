function h = arliss_heading_replay(tMs, Lt, Lh)
%ARLISS_HEADING_REPLAY ログの heading を時刻で引く
%  隣り合う2点の間は「短い回り方向」に線形補間（359°→1° は 0° を通る）。範囲外は端の値。
%#codegen
n = numel(Lt);
if tMs <= Lt(1)
    h = Lh(1);
elseif tMs >= Lt(n)
    h = Lh(n);
else
    k = find(Lt <= tMs, 1, 'last');
    f = (tMs - Lt(k)) / (Lt(k+1) - Lt(k));
    h = Lh(k) + f * arliss_wrap180(Lh(k+1) - Lh(k));
end
h = mod(h, 360);
end
