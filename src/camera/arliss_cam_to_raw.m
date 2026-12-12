function raw = arliss_cam_to_raw(img)
%ARLISS_CAM_TO_RAW 正しい向き（空が上）→ 生の画像（空が左）。rot90(raw,-1) で戻る
%#codegen
raw = rot90(img, 1);
end
