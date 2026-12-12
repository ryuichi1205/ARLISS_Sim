function aec = arliss_cam_auto_aec(L, C)
%ARLISS_CAM_AUTO_AEC 自動露光のモデル：k·(画面の平均輝度)·aec を目標値に合わせる
%#codegen
m = C.cam.k * mean(L(:));
aec = C.cam.aecMax;
if m > 0
    aec = min(max(C.cam.aecAutoTarget / m, C.cam.aecMin), C.cam.aecMax);
end
end
