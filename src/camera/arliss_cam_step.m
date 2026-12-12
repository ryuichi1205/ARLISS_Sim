function [cs, line] = arliss_cam_step(cs, tMs, pose, sunAzEl, sweepReqCount, coneXMode, sweepMode, C)
%ARLISS_CAM_STEP ESP32 のループ：400 ms ごとに 1 枚撮って RED 行を出す。SWEEP 要求で 6 枚撮って露光を選ぶ
%  sweepMode 1：SWD を送らない（今のファーム、selectBestExposure()）/ 2：SWEEP の終わりに SWD を送る
%  line = [ratio flag coneX aec frameCount swdCount]。ratio・coneX は送る文字列と同じ桁に丸める
%#codegen
if sweepReqCount > cs.lastReq
    cs.lastReq = sweepReqCount;
    if cs.sweeping
        cs.pending = true;
    else
        cs.sweeping = true; cs.sweepIdx = 1;
    end
end
if tMs >= cs.nextFrameMs
    cs.nextFrameMs = cs.nextFrameMs + C.frameMs;
    if cs.nextFrameMs <= tMs, cs.nextFrameMs = tMs + C.frameMs; end
    L = arliss_cam_render(pose, sunAzEl, C);
    if cs.sweeping
        if cs.sweepIdx <= numel(C.exposures)
            a = C.exposures(cs.sweepIdx);
        else
            a = arliss_cam_auto_aec(L, C);
        end
        raw = arliss_cam_to_raw(arliss_cam_expose(L, a, 1, sunAzEl, pose, C));
        cs.sweepRed(cs.sweepIdx) = arliss_cam_detect(raw, coneXMode, C);
        if cs.sweepIdx >= 6
            best = -1; bi = 6;
            for k = 1:5
                if cs.sweepRed(k) > best, best = cs.sweepRed(k); bi = k; end
            end
            if cs.sweepRed(6) > best, bi = 6; end
            if bi <= 5, cs.aec = C.exposures(bi); else, cs.aec = -1; end
            if sweepMode == 2, cs.swdCount = cs.swdCount + 1; end
            if cs.pending
                cs.pending = false; cs.sweepIdx = 1;
            else
                cs.sweeping = false;
            end
        else
            cs.sweepIdx = cs.sweepIdx + 1;
        end
    else
        a = cs.aec;
        if a < 0, a = arliss_cam_auto_aec(L, C); end
        raw = arliss_cam_to_raw(arliss_cam_expose(L, a, 1, sunAzEl, pose, C));
        [r, f, cx] = arliss_cam_detect(raw, coneXMode, C);
        cs.frameCount = cs.frameCount + 1;
        cs.line = [round(r*10)/10 double(f) round(cx*100)/100 cs.aec cs.frameCount cs.swdCount];
    end
end
cs.line(6) = cs.swdCount;
line = cs.line;
end
