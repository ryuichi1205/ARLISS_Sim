function img = arliss_cam_expose(L, aec, gain, sunAzEl, pose, C)
%ARLISS_CAM_EXPOSE 放射輝度 → 露光・ゲイン → 頭打ち → ガンマ → フレア → uint8（正しい向きのまま）
%  白飛び：3 色とも 1 に張り付き彩度 0。フレア：光軸と太陽の角度 φ が小さいほど、3 色に同じだけ足す
%#codegen
v = zeros(size(L));
for ch = 1:3
    v(:,:,ch) = min(C.cam.k * L(:,:,ch) * aec * gain * C.cam.wb(ch), 1);
end
y = 255 * v.^(1/C.cam.gamma);
if sunAzEl(2) > 0
    psi = pose(3); p = C.cam.pitchDeg;
    ax = [sind(psi)*cosd(p) cosd(psi)*cosd(p) -sind(p)];
    s  = [sind(sunAzEl(1))*cosd(sunAzEl(2)) cosd(sunAzEl(1))*cosd(sunAzEl(2)) sind(sunAzEl(2))];
    phi = acosd(min(max(ax*s', -1), 1));
    y = y + C.flare.F * exp(-phi / C.flare.sigDeg);
end
img = uint8(min(round(y), 255));
end
