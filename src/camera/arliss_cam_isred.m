function tf = arliss_cam_isred(img, C)
%ARLISS_CAM_ISRED CameraTest.cpp isRedPixel の写し（JPEG→RGB565 の量子化の後で判定）
%  img: uint8 の H×W×3。tf: H×W logical
%#codegen
r = floor(floor(double(img(:,:,1))/8) * 255 / 31);
g = floor(floor(double(img(:,:,2))/4) * 255 / 63);
b = floor(floor(double(img(:,:,3))/8) * 255 / 31);
mx = max(max(r, g), b); mn = min(min(r, g), b);
dl = mx - mn;
sat = dl ./ max(mx, 1);
d1 = max(dl, 1);
hue = zeros(size(r));
isR = mx == r; isG = ~isR & mx == g; isB = ~isR & ~isG;
hr = 60 * rem((g - b) ./ d1, 6);
hg = 60 * ((b - r) ./ d1 + 2);
hb = 60 * ((r - g) ./ d1 + 4);
hue(isR) = hr(isR); hue(isG) = hg(isG); hue(isB) = hb(isB);
hue(hue < 0) = hue(hue < 0) + 360;
if C.red.HUE_LO <= C.red.HUE_HI
    inHue = hue >= C.red.HUE_LO & hue <= C.red.HUE_HI;
else
    inHue = hue >= C.red.HUE_LO | hue <= C.red.HUE_HI;
end
tf = mx >= C.red.MIN_VALUE & mx <= C.red.MAX_VALUE & mx > 0 & ...
     sat >= C.red.MIN_SAT & sat <= C.red.MAX_SAT & dl > 0 & inHue;
end
