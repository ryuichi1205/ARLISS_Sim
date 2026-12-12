function A = arliss_viz_assets(rebuild)
%ARLISS_VIZ_ASSETS 3D 表示用の形（機体・タイヤ・スタビライザ・パラシュート・地面など）を返す
%  A = arliss_viz_assets()      assets/viz/viz_assets.mat があれば読む。無ければ作って保存する
%  A = arliss_viz_assets(true)  作り直す
%  各メッシュは struct（V 頂点 [m]、F 面、N 法線、C 頂点の色 0..1）。面ごとに頂点を分けてある（角ばった見た目）
%  機体座標：x = 前、y = 左、z = 上、原点 = 車軸の真下の地面
%  機体の部品 STL と配置は assets/cansat_parts/（PM の組立ビューアのもの）
if nargin < 1, rebuild = false; end
file = fullfile(arliss_root, 'assets', 'viz', 'viz_assets.mat');
if ~rebuild && isfile(file), S = load(file); A = S.A; return; end

d = fullfile(arliss_root, 'assets', 'cansat_parts');
P = jsondecode(fileread(fullfile(d, 'parts.json')));
L = jsondecode(fileread(fullfile(d, 'placements.json')));
if ~iscell(P), P = num2cell(P); end
if ~iscell(L), L = num2cell(L); end
pf = strings(0); pi_ = [];
for i = 1:numel(P), if isfield(P{i}, 'file'), pf(end+1) = P{i}.file; pi_(end+1) = i; end, end %#ok<AGROW>

zGround = -93; zAxle = -12;                      % 部品座標 [mm]：タイヤの下端、車軸の高さ
body = emptyMesh(); wheel = {emptyMesh(), emptyMesh()}; wheelY = [0 0];
for i = 1:numel(L)
    s = L{i}; p = P{pi_(pf == string(s.file))};
    T = stlread(fullfile(d, s.file)); V = T.Points; F = T.ConnectivityList;
    if size(F, 1) > 20000 && ~startsWith(s.file, 'Tire')      % 細かすぎる基板は間引く
        [F, V] = reducepatch(F, V, 16000);
    end
    col = hex2rgb(p.color);
    X = toRover(V * s.rotation' + s.translation(:)', zGround);
    if startsWith(s.file, 'Tire')
        % タイヤとモータを分ける（モータは回さないので機体側へ）
        ax = find('xyz' == p.split.axis);
        cen = (V(F(:,1), ax) + V(F(:,2), ax) + V(F(:,3), ax)) / 3;
        isMotor = cen < p.split.below;
        body = joinMesh(body, flatMesh(X, F(isMotor, :), hex2rgb(p.split.color)));
        k = 1 + (mean(X(:,2)) < 0);                           % 1 = 左（y > 0）、2 = 右
        Ft = F(~isMotor, :); used = unique(Ft(:));
        wheelY(k) = (min(X(used,2)) + max(X(used,2))) / 2;
        Xw = X - [0 wheelY(k) (zAxle - zGround)/1000];        % 車軸の中心を原点に
        wheel{k} = flatMesh(Xw, Ft, col);
    else
        body = joinMesh(body, flatMesh(X, F, col));
    end
end
A.body = body; A.wheelL = wheel{1}; A.wheelR = wheel{2};
A.wheelY = wheelY; A.wheelR_m = (zAxle - zGround) / 1000;     % タイヤの半径 [m]
A.partsFrameNote = '部品座標 [mm]：x = 車軸、前 = -y、上 = +z';

% ---- スタビライザ（コンベックステープ。寸法は PM のビューアの仮の値）
st = P{cellfun(@(q) isfield(q, 'shape'), P)};
A.stabi = stabiMesh(st, body);

% ---- パラシュート（六角形、対角 1.4 m）・ひも・エンベロープ
A.chute = chuteMesh(0.70, 0.22, [0.93 0.36 0.10], [0.96 0.96 0.94]);
A.chuteLine = 1.6;                                             % 傘のふちから機体までの高さ [m]（仮）
A.lines = linesMesh(0.70, A.chuteLine, 0.004, [0.9 0.9 0.9]);
A.envelope = tubeMesh(0.105, 0.24, [0.85 0.88 0.92]);          % 機体を包む袋（半径・長さ [m]、仮）

% ---- ゴールのコーン（判定用カメラと同じ大きさ）
C = arliss_cam_params();
A.cone = coneMesh(C.cone.R, C.cone.H, [0.90 0.16 0.08]);
A.coneBase = boxMesh([2.6*C.cone.R 2.6*C.cone.R 0.02], [0.12 0.12 0.12]);

% ---- 地面：細かい板（40 m ごとに機体について行く）と、遠くの平らな板
A.groundTile = 40; A.groundHalf = 60; A.groundStep = 0.5;
A.ground = groundMesh(A.groundHalf, A.groundStep, [0.80 0.74 0.62]);
A.far = boxMesh([30000 30000 0.02], [0.78 0.72 0.60]);
A.twoSided = {'stabi', 'chute', 'lines', 'envelope'};      % 裏からも見せる薄い部品

if ~isfolder(fileparts(file)), mkdir(fileparts(file)); end
save(file, 'A');
% course.stl と同じ形式の地形ファイルも出す（細かい板 1 枚ぶん）
stlwrite(triangulation(A.ground.F, A.ground.V), fullfile(arliss_root, 'assets', 'viz', 'arliss_course.stl'));
end

% ======================================================================
function X = toRover(Pmm, zGround)
% 部品座標 [mm] → 機体座標 [m]（前 = -y、左 = +x、上 = +z）
X = [-Pmm(:,2), Pmm(:,1), Pmm(:,3) - zGround] / 1000;
end

function c = hex2rgb(h)
c = sscanf(h(2:end), '%2x')' / 255;
end

function M = emptyMesh()
M = struct('V', zeros(0,3), 'F', zeros(0,3), 'N', zeros(0,3), 'C', zeros(0,3));
end

function M = flatMesh(V, F, col)
% 面ごとに頂点を分け、面の法線を付ける
if isempty(F), M = emptyMesh(); return; end
a = V(F(:,1), :); b = V(F(:,2), :); c = V(F(:,3), :);
n = cross(b - a, c - a, 2); len = sqrt(sum(n.^2, 2)); len(len == 0) = 1; n = n ./ len;
m = size(F, 1);
M.V = reshape(permute(cat(3, a, b, c), [3 1 2]), 3*m, 3);
M.F = reshape(1:3*m, 3, m)';
M.N = repelem(n, 3, 1);
if size(col, 1) == 1, M.C = repmat(col, 3*m, 1); else, M.C = repelem(col, 3, 1); end
end

function M = joinMesh(A, B)
M.V = [A.V; B.V]; M.F = [A.F; B.F + size(A.V, 1)]; M.N = [A.N; B.N]; M.C = [A.C; B.C];
end

function M = gridMesh(X, Y, Z, col)
% 格子の面（表が +z 側）
[r, c] = size(X); id = reshape(1:r*c, r, c);
a = id(1:end-1, 1:end-1); b = id(2:end, 1:end-1); cc = id(2:end, 2:end); dd = id(1:end-1, 2:end);
F = [a(:) b(:) cc(:); a(:) cc(:) dd(:)];
M = flatMesh([X(:) Y(:) Z(:)], F, col);
end

function M = twoSided(M)
% 薄い面。裏からも見えるようにするのは、表示側の TwoSided で行う（A.twoSided の一覧）
end

function M = boxMesh(sz, col)
% 中心が原点の箱（上面が z = 0）
[X, Y, Z] = ndgrid([-0.5 0.5]*sz(1), [-0.5 0.5]*sz(2), [-sz(3) 0]);
V = [X(:) Y(:) Z(:)];
F = convhull(V);
M = flatMesh(V, F, col);
end

function M = coneMesh(R, H, col)
n = 48; t = linspace(0, 2*pi, n+1)'; t(end) = [];
V = [R*cos(t) R*sin(t) zeros(n,1); 0 0 H; 0 0 0];
i = (1:n)'; j = [2:n 1]';
F = [i j repmat(n+1, n, 1); j i repmat(n+2, n, 1)];
M = flatMesh(V, F, col);
end

function M = tubeMesh(R, Lx, col)
% y 軸（車軸）まわりの筒（機体を包む袋）。中心は車軸の高さではなく原点。両面
n = 32; t = linspace(0, 2*pi, n+1);
[T, Y] = meshgrid(t, [-Lx/2 Lx/2]);
M = twoSided(gridMesh(R*cos(T), Y, R*sin(T), col));
end

function M = chuteMesh(R, depth, c1, c2)
% 六角形の傘。中心が高く、ふちが z = 0。6 枚を 2 色で塗り分ける。中心に穴
nr = 8; M = emptyMesh(); r0 = 0.12;
for k = 1:6
    a = (k-1)*pi/3 + [0 pi/3]; col = c1; if mod(k, 2) == 0, col = c2; end
    s = linspace(r0, 1, nr)';
    p1 = R*[cos(a(1)) sin(a(1))]; p2 = R*[cos(a(2)) sin(a(2))];
    X = s*[p1(1) p2(1)]; Y = s*[p1(2) p2(2)];
    Z = depth*(1 - (s*[1 1]).^2);
    M = joinMesh(M, twoSided(gridMesh(X, Y, Z, col)));
end
end

function M = linesMesh(R, H, w, col)
% 傘の 6 つの角から、下の 1 点（z = -H）へのひも
M = emptyMesh();
for k = 1:6
    a = (k-1)*pi/3; p = [R*cos(a) R*sin(a) 0]; q = [0 0 -H];
    t = [-sin(a) cos(a) 0]*w;
    V = [p - t; p + t; q + t; q - t];
    M = joinMesh(M, twoSided(flatMesh(V, [1 2 3; 1 3 4], col)));
end
end

function M = stabiMesh(st, body)
% 機体の後ろへ斜め下に伸び、先が平らに接地するテープ
tp = st.tape; w = tp.width_mm/1000; len = tp.length_mm/1000; foot = tp.foot_length_mm/1000;
col = sscanf(st.color(2:end), '%2x')'/255; fcol = sscanf(st.foot_color(2:end), '%2x')'/255;
x0 = min(body.V(:,1)) + 0.012;                    % ホルダの後ろ端あたり
z0 = 0.075;                                       % ホルダの高さ [m]（仮）
run = sqrt(max((len - foot)^2 - z0^2, 1e-6));
P = [x0 z0; x0 - run 0.002; x0 - run - foot 0.002];
M = emptyMesh(); cols = {col, fcol};
for k = 1:2
    V = [P(k,1) -w/2 P(k,2); P(k,1) w/2 P(k,2); P(k+1,1) w/2 P(k+1,2); P(k+1,1) -w/2 P(k+1,2)];
    M = joinMesh(M, twoSided(flatMesh(V, [1 2 3; 1 3 4], cols{k})));
end
end

function M = groundMesh(half, step, col)
v = -half:step:half; [X, Y] = ndgrid(v, v);
Z = arliss_viz_height(X, Y);
M = gridMesh(X, Y, Z, col);
% 色：うすいタイル模様（1 m と 5 m。動いているのが分かるように）＋ゆるい濃淡＋細かいざらつき。どれも作り物
% 模様は 40 m 周期（1 m・5 m とも 40 m を割り切る）なので、板を 40 m ずつ動かしても継ぎ目が出ない
c = (M.V(M.F(:,1), :) + M.V(M.F(:,2), :) + M.V(M.F(:,3), :)) / 3; k = 2*pi/40;
t1 = mod(floor(c(:,1)) + floor(c(:,2)), 2);                 % 1 m の市松
t5 = mod(floor(c(:,1)/5) + floor(c(:,2)/5), 2);             % 5 m の市松
shade = 1 + 0.022*(t1 - 0.5) + 0.030*(t5 - 0.5) ...
      + 0.015*sin(k*3*c(:,1) - k*2*c(:,2) + 2.0);
rng(7); shade = shade + 0.008*randn(size(shade));
M.C = min(max(M.C .* repelem(shade, 3, 1), 0), 1);
end
