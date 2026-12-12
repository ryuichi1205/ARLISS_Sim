function d = arliss_descent_deriv(h, Ds)
%ARLISS_DESCENT_DERIV パラシュートで降りている間の動き。d = [東向きの速さ; 北向きの速さ; 高さの変化] [m/s]
%  h ：地面からの高さ [m]、Ds：arliss_descent_set の設定
%  落ちる速さ：いつも「重さと空気の抵抗がつり合う速さ」とする。空気が薄い上空ほど速い（v0 は地面の高さでの値）
%  横の動き  ：その高さの風と同じ速さで流される（風の表を高さで直線補間。表の外は端の値）
%  揺れ・回転・開傘の直後の動きは入っていない
%#codegen
vz = Ds.v0 * sqrt(arliss_air_density(Ds.groundAlt) / arliss_air_density(Ds.groundAlt + max(h, 0)));
n = numel(Ds.windH);
u = (min(max(h, Ds.windH(1)), Ds.windH(n)) - Ds.windH(1)) / (Ds.windH(2) - Ds.windH(1));
i = min(floor(u), n - 2); f = u - i;
d = [Ds.windE(i + 1) * (1 - f) + Ds.windE(i + 2) * f; ...
     Ds.windN(i + 1) * (1 - f) + Ds.windN(i + 2) * f; ...
     -vz];
end
