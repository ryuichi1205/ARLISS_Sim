function cs = arliss_cam_init(tMs)
%ARLISS_CAM_INIT ESP32（XIAO_ESP32S3_Sense_CameraTest.ino）の状態。電源 ON で起動時の SWEEP から始まる
%#codegen
cs.nextFrameMs = tMs;
cs.sweeping    = true;     % setup() の selectBestExposure()
cs.sweepIdx    = 1;        % 1..5 = C.exposures、6 = 自動
cs.sweepRed    = zeros(1, 6);
cs.pending     = false;    % SWEEP 中に来た次の要求
cs.aec         = -1;       % 採用中の露光（−1 = 自動）
cs.lastReq     = 0;
cs.frameCount  = 0;
cs.swdCount    = 0;
cs.line        = [0 0 0 -1 0 0];
end
