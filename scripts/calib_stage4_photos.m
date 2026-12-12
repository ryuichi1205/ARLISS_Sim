function K = calib_stage4_photos(photoRoot)
%CALIB_STAGE4_PHOTOS 3 m の写真の「露光ごとの赤%・平均の明るさ」に 3D カメラの明るさを合わせる
%  写真は生の画像（空が左）。4 画素ごとに間引いて arliss_cam_detect(raw,2,C) で赤%。
%  未知数：共通 = 感度 k、ガンマ、コーンの赤の反射率 (3)、地面の反射率、空の明るさ、フレアの強さ
%          組ごと = 太陽とカメラの向きの差（向きの記録が無いので 0:15:345 から最良を選ぶ）
%  K.params（決めた値）, K.bundles, K.meas{i}, K.sim{i}, K.relAz, K.rmse。図 out/stage4_calib.png
if nargin < 1 || isempty(photoRoot)
    photoRoot = fullfile(getenv('USERPROFILE'), 'ARS-main', 'tests', 'ConeFieldTuner', 'ARLISS_0914');
end
C0 = arliss_cam_params();
halo = C0.halo; C0.halo.Gs = 0;   % 輪は calib_stage4_halo で別に合わせる（ここでは切る）
B = loadBundles(photoRoot, C0);
fprintf('3 m の組: %d 組\n', numel(B));

% 速くするため、組×向きごとに「当たったもの・直射・空の形」を先に作り、明るさの値だけ変えて合成する
G = cell(numel(B), 24); raz = 0:15:345;
for i = 1:numel(B)
    for r = 1:24
        G{i, r} = basis([0 -3 0], [raz(r) B(i).sun(2)], C0, B(i).type);
    end
end
% θ = [log k, gamma, rhoR, rhoG, rhoB, groundRho, log skyLz, flareF]
th0 = [log(0.25) 2.2 0.55 0.06 0.05 0.37 log(0.15) 40];   % 固定の初期値（arliss_cam_params の今の値によらず同じ結果にする）
opt = optimset('Display', 'off', 'MaxFunEvals', 800, 'MaxIter', 600, 'TolX', 1e-3, 'TolFun', 1e-3);
% 粗い格子（k とガンマ）で向きを選ぶ → 向き固定で fminsearch → 向きを選び直す → もう一度
best = inf;
for lk = log([0.05 0.1 0.25 0.5 1 2])
    for gm = [1.8 2.2]
        th = th0; th(1) = lk; th(2) = gm;
        [j, ~, ri] = cost(th, B, C0, G, 1:24);
        if j < best, best = j; thB = th; rIdx = ri; end
    end
end
for pass = 1:2
    thB = fminsearch(@(th) cost(th, B, C0, G, rIdx), thB, opt);
    [~, ~, rIdx] = cost(thB, B, C0, G, 1:24);
end
[J, sim, rIdx, C] = cost(thB, B, C0, G, rIdx);
relAz = raz(rIdx);
C.cam.aecAutoTarget = fitAuto(B, relAz, C);
C.halo = halo;                     % 返す値・図には輪を戻す

K.params = C; K.bundles = {B.name}; K.relAz = relAz;
K.meas = arrayfun(@(b) [b.aec(:) b.red(:) b.mean(:)], B, 'UniformOutput', false);
K.sim = sim; K.J = J;
dr = cell2mat(cellfun(@(m, s) m(:,2) - s(:,2), K.meas(:), sim(:), 'UniformOutput', false));
K.rmse = sqrt(mean(dr.^2));
od = fullfile(arliss_root(), 'out'); if ~isfolder(od), mkdir(od); end
save(fullfile(od, 'stage4_calib.mat'), 'K');
plotCalib(K, B, photoRoot);
fprintf('k %.4f gamma %.2f coneRho [%.3f %.3f %.3f] ground %.3f skyLz %.3f flareF %.1f autoTarget %.4f | 赤%% RMSE %.2f\n', ...
    C.cam.k, C.cam.gamma, C.cone.rho, C.ground.rho(1), C.sky.Lz, C.flare.F, C.cam.aecAutoTarget, K.rmse);
end

function B = loadBundles(root, C)
d = dir(fullfile(root, '2026*'));
B = struct('name', {}, 'aec', {}, 'red', {}, 'mean', {}, 'autoMean', {}, 'sun', {}, 'type', {}, 'files', {});
for i = 1:numel(d)
    md = jsondecode(fileread(fullfile(root, d(i).name, 'metadata.json')));
    sh = md.shots; a = []; r = []; m = []; am = NaN; files = {};
    for j = 1:numel(sh)
        if iscell(sh), s = sh{j}; else, s = sh(j); end
        if ~isempty(s.gain) && s.gain ~= 1, continue; end
        I = imread(fullfile(root, d(i).name, s.filename));
        I4 = I(1:4:end, 1:4:end, :);
        if isempty(s.aec)
            am = mean(double(I4(:)));
        else
            a(end+1) = s.aec; r(end+1) = arliss_cam_detect(I4, 2, C); m(end+1) = mean(double(I4(:))); %#ok<AGROW>
            files{end+1} = s.filename; %#ok<AGROW>
        end
    end
    if isempty(r) || max(r) < 1 || max(r) > 4, continue; end   % 3 m の組（ユーザー：3 m で撮った組 = 赤 1〜4%）
    t = datetime(md.created_at, 'InputFormat', 'yyyy-MM-dd''T''HH:mm:ssXXX', 'TimeZone', 'UTC');
    P = arliss_params();
    [az, el] = arliss_sun_pos(datenum(t), P.GOAL_LAT, P.GOAL_LNG);
    k = numel(B) + 1;
    B(k).name = d(i).name; B(k).aec = a; B(k).red = r; B(k).mean = m; B(k).autoMean = am;
    B(k).sun = [az el]; B(k).files = files;
    if hour(t) < 12, B(k).type = 3; else, B(k).type = 2; end   % UTC 00 時台 = JST 09 時台（砂漠・棒）、UTC 16 時台 = JST 01 時台（白い帯）
end
end

function C = applyTheta(th, C)
C.cam.k = exp(th(1)); C.cam.gamma = min(max(th(2), 1.2), 3.5);
C.cone.rho = min(max(th(3:5), 0.005), 1);
C.ground.rho = min(max(th(6), 0.02), 1) * [1.0 0.95 0.88];
C.sky.Lz = exp(th(7)); C.flare.F = max(th(8), 0);
end

function [J, sim, rIdx, C] = cost(th, B, C0, G, cand)
% cand: 試す向きの番号。1 個なら組ごとに固定、行列 (numel(B)×1) でも可
C = applyTheta(th, C0);
J = 0; sim = cell(size(B)); rIdx = zeros(size(B));
for i = 1:numel(B)
    if numel(cand) == numel(B), cs = cand(i); else, cs = cand; end
    bj = inf;
    for r = cs
        L = compose(G{i, r}, C);
        s = zeros(numel(B(i).aec), 3);
        for j = 1:numel(B(i).aec)
            img = arliss_cam_expose(L, B(i).aec(j), 1, G{i, r}.sun, [0 -3 0], C);
            s(j,:) = [B(i).aec(j) arliss_cam_detect(arliss_cam_to_raw(img), 2, C) mean(double(img(:)))];
        end
        jj = sum((s(:,2) - B(i).red(:)).^2) + sum(((s(:,3) - B(i).mean(:))/10).^2);
        if jj < bj, bj = jj; sim{i} = s; rIdx(i) = r; end
    end
    J = J + bj;
end
end

function g = basis(pose, sun, C, type)
% 明るさの値に線形な部分を分けて持つ
C.cone.type = type;
U = C; U.cone.rho = [1 0 0]; U.ground.rho = [0 1 0]; U.sky.rgb = [0 0 1];
U.cone.stripeRho = [0 0 0]; U.cone.poleRho = [0 0 0]; U.sky.Lz = 1; U.sun.E = 1;
R1 = arliss_cam_render(pose, sun, U);
U.sky.Lz = 0;
R2 = arliss_cam_render(pose, sun, U);
V = U; V.cone.rho = [0 0 0]; V.cone.stripeRho = [1 1 1]; V.cone.poleRho = [1 1 1]; V.ground.rho = [0 0 0];
R3 = arliss_cam_render(pose, sun, V);
g.disk = R1(:,:,1) >= C.sun.diskL & R1(:,:,3) >= C.sun.diskL;
g.cone = R1(:,:,1) > 0 & ~g.disk;
g.ground = R1(:,:,2) > 0 & ~g.disk;
g.sky = R1(:,:,3) > 0 & ~g.disk;
g.other = ~(g.disk | g.cone | g.ground | g.sky);      % 白い帯・棒
g.dirCone = R2(:,:,1); g.dirGround = R2(:,:,2); g.dirOther = R3(:,:,1);
g.skyShape = R1(:,:,3);
g.otherRho = C.cone.stripeRho; if type == 3, g.otherRho = C.cone.poleRho; end
g.sun = sun;
end

function L = compose(g, C)
L = zeros([size(g.cone) 3]);
for ch = 1:3
    v = zeros(size(g.cone));
    v(g.cone)   = C.cone.rho(ch)   * (g.dirCone(g.cone) + C.sky.Lz);
    v(g.ground) = C.ground.rho(ch) * (g.dirGround(g.ground) + C.sky.Lz);
    v(g.other)  = g.otherRho(ch)   * (g.dirOther(g.other) + C.sky.Lz);
    v(g.sky)    = C.sky.Lz * C.sky.rgb(ch) * g.skyShape(g.sky);
    v(g.disk)   = C.sun.diskL;
    L(:,:,ch) = v;
end
end

function tgt = fitAuto(B, relAz, C)
% 自動の 1 枚の平均の明るさになる aec を求め、そのときの k·平均輝度·aec を目標値とする
t = [];
for i = 1:numel(B)
    if isnan(B(i).autoMean), continue; end
    Cb = C; Cb.cone.type = B(i).type;
    L = arliss_cam_render([0 -3 0], [relAz(i) B(i).sun(2)], Cb);
    f = @(a) mean(double(reshape(arliss_cam_expose(L, a, 1, [relAz(i) B(i).sun(2)], [0 -3 0], Cb), [], 1))) - B(i).autoMean;
    a = fzero(f, [0.05 1200]);
    t(end+1) = C.cam.k * mean(L(:)) * a; %#ok<AGROW>
end
tgt = median(t);
end

function plotCalib(K, B, root)
n = numel(B); f = figure('Color', 'w', 'Position', [50 50 1500 320*ceil(n/3)]);
tl = tiledlayout(f, ceil(n/3), 6, 'TileSpacing', 'compact');
for i = 1:n
    ax = nexttile(tl); hold(ax, 'on'); grid(ax, 'on');
    plot(ax, K.meas{i}(:,1), K.meas{i}(:,2), 'ko-', 'DisplayName', '写真');
    plot(ax, K.sim{i}(:,1), K.sim{i}(:,2), 'r.-', 'DisplayName', 'sim');
    set(ax, 'XScale', 'log'); xlabel(ax, 'aec'); ylabel(ax, '赤%');
    title(ax, sprintf('%s 太陽との差 %d°', B(i).name(10:15), K.relAz(i)), 'FontSize', 8);
    ax = nexttile(tl);
    [~, j] = max(B(i).red);
    U = rot90(imread(fullfile(root, B(i).name, B(i).files{j})), -1);
    C = K.params; C.cone.type = B(i).type;
    L = arliss_cam_render([0 -3 0], [K.relAz(i) B(i).sun(2)], C);
    S = arliss_cam_expose(L, B(i).aec(j), 1, [K.relAz(i) B(i).sun(2)], [0 -3 0], C);
    imshow([imresize(U, [160 120]) S], 'Parent', ax);
    title(ax, sprintf('写真 | sim（aec %d）', B(i).aec(j)), 'FontSize', 8);
end
exportgraphics(f, fullfile(arliss_root(), 'out', 'stage4_calib.png'), 'Resolution', 100); close(f);
end
