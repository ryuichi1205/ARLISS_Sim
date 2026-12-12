function H = calib_stage4_halo()
%CALIB_STAGE4_HALO 太陽の輪（C.halo）を写真の「aec ごとの輪の赤%」に合わせる
%  目標：ARLISS_0914 で太陽が写った写真の、太陽から 150 px（VGA）以内の赤画素の割合の平均（2026-12-05 に数えた値）
%  sim：コーンに背を向け（コーンが写らない）、太陽を画面内の 3 か所に置き、赤% の平均を合わせる
%  未知数：n（θ^(−n) の傾き）、tint の G・B、log Gs。結果は H（arliss_cam_params の C.halo に手で書き写す）
T = [1 .47; 2 .29; 3 .19; 4 .19; 5 .19; 6 .20; 8 .13; 10 .11; 12 .10];   % [aec 輪%]
C = arliss_cam_params(); C.halo.Gs = 0; pose = [0 -8 180];
suns = [180 5; 184 10; 176 14];
Hu = C.cam.W; Wu = C.cam.H; [cc, rr] = meshgrid(1:Wu, 1:Hu);
xn = (2*(cc - 0.5)/Wu - 1) * tand(C.cam.hfovUprightDeg/2);
yn = (1 - 2*(rr - 0.5)/Hu) * tand(C.cam.vfovUprightDeg/2);
dx = -xn; dy = -ones(size(xn)); dz = yn; nn = sqrt(dx.^2 + dy.^2 + dz.^2);   % 南向きの視線
S = struct('L0', {}, 'th', {}, 'sA', {});
for k = 1:size(suns, 1)
    sA = suns(k, :); s = [sind(sA(1))*cosd(sA(2)) cosd(sA(1))*cosd(sA(2)) sind(sA(2))];
    S(k).L0 = arliss_cam_render(pose, sA, C); S(k).sA = sA;
    S(k).th = acosd(min((dx*s(1) + dy*s(2) + dz*s(3)) ./ nn, 1));
end
opts = optimset('MaxFunEvals', 500, 'Display', 'off'); best = inf;
for n0 = [1.5 2.5 3.5], for t0 = [0.5 0.65], for g0 = [0 2 4]
    [q, e] = fminsearch(@(q) err(q, S, T, pose, C), [n0 t0 t0 g0], opts);
    if e < best, best = e; bq = q; end
end, end, end
[e, h] = err(bq, S, T, pose, C);
H.n = bq(1); H.tint = [1 bq(2) bq(3)]; H.Gs = exp(bq(4)); H.err = e; H.target = T; H.sim = h;
fprintf('n %.3f  tint [1 %.3f %.3f]  Gs %.4g  二乗誤差 %.4f\n', H.n, bq(2), bq(3), H.Gs, e);
end

function [e, h] = err(q, S, T, pose, C)
n = q(1); tint = [1 q(2) q(3)]; Gs = exp(q(4));
h = zeros(size(T, 1), 1);
if any(tint < 0) || any(tint > 1.2) || n < 0.5 || n > 6, e = 1e3; return; end
for k = 1:numel(S)
    g = Gs * max(S(k).th, C.halo.minDeg).^(-n); L = S(k).L0;
    for ch = 1:3, L(:,:,ch) = L(:,:,ch) + g*tint(ch); end
    for a = 1:size(T, 1)
        m = arliss_cam_isred(arliss_cam_expose(L, T(a,1), 1, S(k).sA, pose, C), C);
        h(a) = h(a) + 100*mean(m(:)) / numel(S);
    end
end
e = sum((h - T(:,2)).^2);
end
