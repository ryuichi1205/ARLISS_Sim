function L = arliss_cam_render(pose, sunAzEl, C)
%ARLISS_CAM_RENDER 3D 空間（地面・空・太陽・コーン）を正しい向き（空が上）で撮った放射輝度画像
%  pose = [x y psiDeg]（東・北 [m]、真方位 [deg]）、sunAzEl = [方位 高度] [deg]
%  L: (C.cam.W) 行 × (C.cam.H) 列 × 3（= 160×120×3、行 上→下、列 左→右）
%#codegen
Hu = C.cam.W; Wu = C.cam.H;              % 正しい向きは生の画像の縦横が入れ替わる
psi = pose(3); p = C.cam.pitchDeg;
fwd = [sind(psi) cosd(psi) 0];
rgt = [cosd(psi) -sind(psi) 0];
up  = [0 0 1];
f2  = fwd*cosd(p) - up*sind(p);           % 下向きに p 傾ける
u2  = up*cosd(p) + fwd*sind(p);
o   = [pose(1) pose(2) C.cam.height];
s   = [sind(sunAzEl(1))*cosd(sunAzEl(2)) cosd(sunAzEl(1))*cosd(sunAzEl(2)) sind(sunAzEl(2))];
sunUp = sunAzEl(2) > 0;

[cc, rr] = meshgrid(1:Wu, 1:Hu);
xn = (2*(cc - 0.5)/Wu - 1) * tand(C.cam.hfovUprightDeg/2);
yn = (1 - 2*(rr - 0.5)/Hu) * tand(C.cam.vfovUprightDeg/2);
dx = f2(1) + xn*rgt(1) + yn*u2(1);
dy = f2(2) + xn*rgt(2) + yn*u2(2);
dz = f2(3) + xn*rgt(3) + yn*u2(3);
nrm = sqrt(dx.^2 + dy.^2 + dz.^2);
dx = dx./nrm; dy = dy./nrm; dz = dz./nrm;

% ---- 当たり：コーン・棒・地面 ----
[tc, kind] = hitCone(o, dx, dy, dz, C);  % kind 1 コーン, 2 棒
tg = inf(Hu, Wu);
dn = dz < -1e-9;
tg(dn) = -o(3) ./ dz(dn);
isCone = isfinite(tc) & tc <= tg;
isGround = ~isCone & isfinite(tg);

L = zeros(Hu, Wu, 3);
% ---- 空 ----
cosTh = dx*s(1) + dy*s(2) + dz*s(3);
th = acosd(min(max(cosTh, -1), 1));
skyL = C.sky.Lz * (1 + C.sky.a*exp(-th/C.sky.sigDeg));
disk = sunUp & th < C.sun.diskDeg;
for ch = 1:3
    Lc = skyL * C.sky.rgb(ch);
    Lc(disk) = C.sun.diskL;
    L(:,:,ch) = Lc;
end
% ---- 地面 ----
px = o(1) + tg.*dx; py = o(2) + tg.*dy;
direct = zeros(Hu, Wu);
if sunUp
    sh = shadowed(px, py, zeros(Hu, Wu), s, C);
    direct = C.sun.E * s(3) * double(~sh);
end
for ch = 1:3
    Lc = L(:,:,ch);
    g = C.ground.rho(ch) * (direct + C.sky.Lz);
    Lc(isGround) = g(isGround);
    L(:,:,ch) = Lc;
end
% ---- コーン・棒 ----
qx = o(1) + tc.*dx; qy = o(2) + tc.*dy; qz = o(3) + tc.*dz;
k = C.cone.R / C.cone.H;
rq = sqrt(qx.^2 + qy.^2);
nx = qx; ny = qy; nz = k*rq;             % 円錐の法線
pole = kind == 2;
nz(pole) = 0;
nn = sqrt(nx.^2 + ny.^2 + nz.^2) + 1e-12;
cosI = (nx*s(1) + ny*s(2) + nz*s(3)) ./ nn;
dirC = zeros(Hu, Wu);
if sunUp
    dirC = C.sun.E * max(cosI, 0);
end
stripe = false(Hu, Wu);
if C.cone.type == 2
    for b = 1:size(C.cone.stripeZ, 1)
        stripe = stripe | (qz >= C.cone.stripeZ(b,1) & qz <= C.cone.stripeZ(b,2));
    end
end
for ch = 1:3
    rho = C.cone.rho(ch) * ones(Hu, Wu);
    rho(stripe) = C.cone.stripeRho(ch);
    rho(pole) = C.cone.poleRho(ch);
    Lc = L(:,:,ch);
    v = rho .* (dirC + C.sky.Lz);
    Lc(isCone) = v(isCone);
    L(:,:,ch) = Lc;
end
% ---- 太陽の輪（レンズのにじみ：写っているもの全部に足す）----
if sunUp
    g = C.halo.Gs * max(th, C.halo.minDeg).^(-C.halo.n);
    for ch = 1:3
        L(:,:,ch) = L(:,:,ch) + g * C.halo.tint(ch);
    end
end
end

function [t, kind] = hitCone(o, dx, dy, dz, C)
% 視線とコーン（0 ≤ z ≤ H）・棒（type 3）の最初の交点
H = C.cone.H; k = C.cone.R / H;
ox = o(1); oy = o(2); hz = H - o(3);
a = dx.^2 + dy.^2 - k^2*dz.^2;
b = 2*(ox*dx + oy*dy) + 2*k^2*hz*dz;
c = ox^2 + oy^2 - k^2*hz^2;
t = inf(size(dx));
disc = b.^2 - 4*a.*c;
ok = disc >= 0 & abs(a) > 1e-12;
sq = sqrt(max(disc, 0));
for sgn = [-1 1]
    tt = (-b + sgn*sq) ./ (2*a + (abs(a) <= 1e-12));
    z = o(3) + tt.*dz;
    good = ok & tt > 1e-6 & z >= 0 & z <= H & tt < t;
    t(good) = tt(good);
end
kind = double(isfinite(t));
if C.cone.type == 3
    pr = C.cone.poleR;
    a2 = dx.^2 + dy.^2;
    b2 = 2*(ox*dx + oy*dy);
    c2 = ox^2 + oy^2 - pr^2;
    d2 = b2.^2 - 4*a2.*c2;
    ok2 = d2 >= 0 & a2 > 1e-12;
    tt = (-b2 - sqrt(max(d2, 0))) ./ (2*a2 + (a2 <= 1e-12));
    z = o(3) + tt.*dz;
    good = ok2 & tt > 1e-6 & z >= 0 & z <= C.cone.poleTop & tt < t;
    t(good) = tt(good);
    kind(good) = 2;
end
end

function sh = shadowed(px, py, pz, s, C)
% 地面の点から太陽への視線がコーン（と棒）に当たるか
sh = false(size(px));
H = C.cone.H; k = C.cone.R / H;
hz = H - pz;
a = s(1)^2 + s(2)^2 - k^2*s(3)^2;
b = 2*(px*s(1) + py*s(2)) + 2*k^2*hz*s(3);
c = px.^2 + py.^2 - k^2*hz.^2;
if abs(a) > 1e-12
    disc = b.^2 - 4*a*c;
    sq = sqrt(max(disc, 0));
    for sgn = [-1 1]
        tt = (-b + sgn*sq) / (2*a);
        z = pz + tt*s(3);
        sh = sh | (disc >= 0 & tt > 1e-6 & z >= 0 & z <= H);
    end
end
if C.cone.type == 3
    pr = C.cone.poleR; a2 = s(1)^2 + s(2)^2;
    if a2 > 1e-12
        b2 = 2*(px*s(1) + py*s(2)); c2 = px.^2 + py.^2 - pr^2;
        d2 = b2.^2 - 4*a2*c2;
        tt = (-b2 - sqrt(max(d2, 0))) / (2*a2);
        z = pz + tt*s(3);
        sh = sh | (d2 >= 0 & tt > 1e-6 & z <= C.cone.poleTop);
    end
end
end
