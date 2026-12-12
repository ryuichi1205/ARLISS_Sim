function make_stage4_video(r, file, maxSec)
%MAKE_STAGE4_VIDEO run_stage4 の 1 本（R.runs(k)）から MP4 を作る
%  左：斜め上からの 3D（地面・コーン・影・太陽の向き・軌跡・ローバー）
%  右：その時刻のカメラ画像（正しい向き、赤と判定した画素を緑で強調）と 赤%・coneX・状態・aec
%  0.4 s ごとに 1 コマ、10 fps（実時間の 4 倍）。記録の位置・向き・aec から画像を作り直す
%  maxSec：先頭から何秒ぶんだけ作るか（既定 全部）
if nargin < 3 || isempty(maxSec), maxSec = inf; end
C = arliss_cam_params(); P = arliss_params();
T = r.traj; t = T(:,1);
names = {'DETECT', 'ROTATE', 'DRIVE', 'GNSS', 'CHARGE', 'CONTACT_CHECK'};
tf = 0:0.4:min(t(end), maxSec);
v = VideoWriter(file, 'MPEG-4'); v.FrameRate = 10; open(v);
fig = figure('Color', 'w', 'Position', [50 50 1280 640], 'Visible', 'off');
axL = axes(fig, 'Position', [0.03 0.08 0.55 0.86]);
axR = axes(fig, 'Position', [0.62 0.20 0.30 0.74]);
txt = annotation(fig, 'textbox', [0.60 0.02 0.38 0.16], 'EdgeColor', 'none', 'FontSize', 11);
[cx, cy, cz] = cylinder([C.cone.R 0], 40); cz = cz * C.cone.H;
for k = 1:numel(tf)
    i = find(t <= tf(k), 1, 'last');
    pose = T(i, 2:4);
    utc = r.todStartH; utc = datenum(C.date) + (utc + tf(k)/3600 - C.utcOffsetH)/24;
    [az, el] = arliss_sun_pos(utc, P.GOAL_LAT, P.GOAL_LNG);
    % ---- 左：3D ----
    cla(axL); hold(axL, 'on');
    lim = max(3, 1.2*max(hypot(T(1:i,2), T(1:i,3))));   % その時刻までの軌跡が入る広さ
    patch(axL, [-lim lim lim -lim], [-lim -lim lim lim], [0 0 0 0], [0.80 0.76 0.68], 'EdgeColor', 'none');
    if el > 0
        tip = -C.cone.H / tand(el) * [sind(az) cosd(az)];
        n = [cosd(az) -sind(az)] * C.cone.R;
        patch(axL, [n(1) tip(1) -n(1)], [n(2) tip(2) -n(2)], [1 1 1]*1e-3, [0.45 0.42 0.38], 'EdgeColor', 'none');
        quiver3(axL, 0, 0, 1.2, 0.8*sind(az)*cosd(el), 0.8*cosd(az)*cosd(el), 0.8*sind(el), 0, ...
            'Color', [1 0.7 0], 'LineWidth', 2, 'MaxHeadSize', 0.6);
    end
    surf(axL, cx, cy, cz, 'FaceColor', [0.9 0.2 0.1], 'EdgeColor', 'none');
    plot3(axL, T(1:i,2), T(1:i,3), 0.01*ones(i,1), '-', 'Color', [0 0.45 0.74], 'LineWidth', 1.2);
    drawRover(axL, pose, P);
    axis(axL, 'equal'); xlim(axL, [-lim lim]); ylim(axL, [-lim lim]); zlim(axL, [0 1.5]);
    view(axL, mod(pose(3), 360) - 180 + 30, 35); grid(axL, 'on');
    xlabel(axL, '東 [m]'); ylabel(axL, '北 [m]');
    title(axL, sprintf('%s   t = %5.1f s   太陽 方位 %.0f° 高度 %.0f°', r.label, tf(k), az, el));
    % ---- 右：カメラ ----
    aec = T(i, 9);
    L = arliss_cam_render(pose, [az el], C);
    if aec < 0, aec = arliss_cam_auto_aec(L, C); end
    img = arliss_cam_expose(L, aec, 1, [az el], pose, C);
    m = arliss_cam_isred(img, C);
    show = img; g = show(:,:,2); g(m) = 255; show(:,:,2) = g;
    image(axR, show); axis(axR, 'image', 'off');
    title(axR, 'カメラ（正しい向き、緑 = 赤と判定）');
    st = T(i, 5); if st >= 0 && st <= 5, sname = names{st+1}; else, sname = '-'; end
    aStr = sprintf('%g', T(i,9)); if T(i,9) < 0, aStr = '自動'; end
    txt.String = sprintf('状態 %s   モータ %d\n赤%% %.1f   coneX %+.2f   aec %s\nコーンまで %.2f m', ...
        sname, T(i,6), T(i,7), T(i,8), aStr, hypot(pose(1), pose(2)));
    writeVideo(v, getframe(fig));
end
close(v); close(fig);
end

function drawRover(ax, pose, P)
L = P.ROVER_FRONT_M; W = P.W/2 + 0.03;
c = [-0.05 L L -0.05; -W -W W W];                % 前 = +x（ローバー座標）、左右 = y
ang = 90 - pose(3);                               % 真方位 → 数学の角度
Rm = [cosd(ang) -sind(ang); sind(ang) cosd(ang)];
p = Rm * [c(1,:); -c(2,:)] + pose(1:2)';
patch(ax, p(1,:), p(2,:), 0.05*ones(1,4), [0.2 0.2 0.2], 'FaceAlpha', 0.8);
f = Rm * [L; 0] + pose(1:2)';
plot3(ax, [pose(1) f(1)], [pose(2) f(2)], [0.06 0.06], 'y-', 'LineWidth', 2);
end
