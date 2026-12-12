function [ratio, flag, coneX] = arliss_cam_detect(raw, coneXMode, C)
%ARLISS_CAM_DETECT ESP32 の赤判定（calcRedGrid＋updateRedDetection の写し）
%  raw: 生の画像（空が左）uint8 H×W×3。ratio: 赤% [0-100]、flag: ratio ≥ DETECT_PCT
%  coneXMode 1: 正しい向き（rot90(raw,-1)）の列で重心（既定、まっすぐ近づける）
%            2: 生の画像の 16 列で重心（今のファーム）
%#codegen
red = arliss_cam_isred(raw, C);
ratio = 100 * sum(red(:)) / numel(red);
flag = ratio >= C.red.DETECT_PCT;
if coneXMode == 1
    m = rot90(red, -1); nC = C.gridRows; nR = C.gridCols;   % 生の 12 行が正しい向きの 12 列
else
    m = red;            nC = C.gridCols; nR = C.gridRows;
end
[h, w] = size(m);
cy = min(floor((0:h-1)' * nR / h), nR-1);
cx = min(floor((0:w-1) * nC / w), nC-1);
colRed = zeros(1, nC);
for c = 0:nC-1
    inC = cx == c;
    for r = 0:nR-1
        inR = cy == r;
        tot = sum(inR) * sum(inC);
        colRed(c+1) = colRed(c+1) + 100 * sum(sum(m(inR, inC))) / tot;
    end
end
wsum = sum(colRed .* (0:nC-1)); wt = sum(colRed);
coneX = 0;
if wt > 0
    coneX = (wsum / wt) / (nC - 1) - 0.5;
end
end
