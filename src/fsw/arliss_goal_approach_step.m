function [st, cmd, gdone] = arliss_goal_approach_step(st, sens, line, tMs, P)
%ARLISS_GOAL_APPROACH_STEP PhaseGoalApproach::run / isDone の写し（phase_goal_approach.cpp）
%  line = [ratio flag coneX aec frameCount swdCount]（ESP32 の最新の RED 行と SWD の数）
%  cmd: MotorCmd（P.PWM の行番号 − 1）。gdone: 0 継続 / 1 接触確定 / 2 タイムアウト
%  スタック検知は実機でもスタブ（常に false）なので入れない
%#codegen
G = P.goal;
now = tMs;
dt = (now - st.gLastRunMs) / 1000;
st.gLastRunMs = now;
ratio = line(1); coneX = line(3); seq = line(5); swd = line(6);
[st, gnssCmd] = navPlusStep(st, sens, now, P);
cmd = 0; gdone = 0;

% ---- isDone ----
if st.gContact
    gdone = 1; return
end
if now - st.phaseStartMs >= G.TIMEOUT_MS
    gdone = 2; return
end

% ---- 露光再測定の完了待ち ----
if st.gWaiting
    if st.gWaitStartMs < 0
        st.gWaitStartMs = now; st.gSeqAtStart = seq;
    end
    if ~st.gGotDone && swd > st.gSwdSeen          % camTakeSweepDone()
        st.gGotDone = true; st.gSwdSeen = swd;
    end
    fresh = (seq - st.gSeqAtStart) >= G.FRESH_FRAMES;
    if (st.gGotDone && fresh) || (now - st.gWaitStartMs >= G.SWEEP_WAIT_TIMEOUT_MS)
        st.gWaiting = false;
        st.gState = st.gAfter;
        st.gStampMs = now;
    else
        return
    end
end

switch st.gState
    case 0   % DETECT
        if now - st.gStampMs < G.RED_SETTLE_MS, return; end
        if ratio >= G.CHARGE_RED && abs(coneX) <= G.CONE_CENTER
            st.gState = 4; st.gStampMs = now;
        elseif ratio >= G.RED_DRIVE_START
            st.rotCount = 0;
            if coneX < -G.CONE_CENTER
                st.gPulseCmd = 10; st.gPulseMs = G.TURN_PULSE_MS;    % LEFT_ONLY
            elseif coneX > G.CONE_CENTER
                st.gPulseCmd = 11; st.gPulseMs = G.TURN_PULSE_MS;    % RIGHT_ONLY
            else
                st.gPulseCmd = 6;  st.gPulseMs = G.FORWARD_PULSE_MS; % FWD_SLOW
            end
            st.gState = 2; st.gStampMs = now;
        elseif st.rotCount >= G.SEARCH_MAX_ROTATE
            st.gState = 3; st.rotCount = 0; st.gStampMs = now;
            st = navReset(st, now);
        else
            if st.rotCount == 0 && sens.gpsValid
                target = arliss_bearingDeg(sens.lat, sens.lng, P.GOAL_LAT, P.GOAL_LNG);
                d = arliss_wrap180(target - (sens.heading + P.HEADING_BIAS_CORRECTION_DEG));
                st.gTurnTarget = abs(d);
                st.gTurnLeft = d < 0;
            else
                st.gTurnTarget = G.SEARCH_STEP_DEG;
                st.gTurnLeft = false;
            end
            st.gState = 1; st.gTurnAccum = 0; st.gRotateStartMs = now;
        end
    case 1   % ROTATE
        if st.gTurnLeft, cmd = 9; else, cmd = 5; end
        st.gTurnAccum = st.gTurnAccum + abs(sens.gyroZ) * dt;
        if st.gTurnAccum >= st.gTurnTarget
            cmd = 0;
            st.rotCount = st.rotCount + 1;
            st = requestSweepAndWait(st, 0);
        elseif now - st.gRotateStartMs >= G.ROTATE_TIMEOUT_MS
            st.gState = 3; st.rotCount = 0; st.gStampMs = now;
            st = navReset(st, now);
        end
    case 2   % DRIVE
        cmd = st.gPulseCmd;
        if now - st.gStampMs >= st.gPulseMs
            cmd = 0;
            st.gState = 0; st.gStampMs = now;
        end
    case 4   % CHARGE
        cmd = 6;
        if now - st.gStampMs >= G.CHARGE_MS
            cmd = 0;
            st = requestSweepAndWait(st, 5);
        end
    case 5   % CONTACT_CHECK
        if now - st.gStampMs < G.RED_SETTLE_MS, return; end
        if ratio >= G.CONTACT_RED && abs(coneX) <= G.CONE_CENTER
            st.gContact = true;
        else
            st.gState = 0; st.rotCount = 0; st.gStampMs = now;
        end
    otherwise   % 3 GNSS
        cmd = gnssCmd;                       % FORWARD/LEFT/RIGHT → 低速版
        if gnssCmd == 1, cmd = 6; elseif gnssCmd == 3, cmd = 7; elseif gnssCmd == 4, cmd = 8; end
        if now - st.gStampMs >= G.GNSS_TIME_MS
            st.gState = 0; st.rotCount = 0; st.gStampMs = now;
        end
end
end

function st = requestSweepAndWait(st, next)
st.sweepReqCount = st.sweepReqCount + 1;    % camRequestSweep()
st.gWaiting = true; st.gGotDone = false; st.gWaitStartMs = -1; st.gAfter = next;
end

function st = navReset(st, now)
st.navState = 0; st.navStartMs = now; st.navSumLat = 0; st.navSumLng = 0; st.navN = 0;
st.navHaveLast = false;
end

function [st, cmd] = navPlusStep(st, s, now, P)
% NavigationPlus::steerCmd（navigation_plus.cpp）。毎ループ呼ばれ、平均化を並行して続ける
G = P.goal; cmd = 0;
if st.navState == 0
    if s.gpsValid
        isNew = ~st.navHaveLast || s.lat ~= st.navLastLat || s.lng ~= st.navLastLng;
        st.navLastLat = s.lat; st.navLastLng = s.lng; st.navHaveLast = true;
        if isNew
            st.navSumLat = st.navSumLat + s.lat; st.navSumLng = st.navSumLng + s.lng;
            st.navN = st.navN + 1;
        end
    end
    enough = st.navN >= G.NAV_SAMPLE_COUNT;
    tout = (now - st.navStartMs) >= G.NAV_SAMPLE_TIMEOUT_MS;
    if enough || (tout && st.navN > 0)
        st.navAvgLat = st.navSumLat / st.navN; st.navAvgLng = st.navSumLng / st.navN;
        st.navState = 1; st.navStartMs = now;
    elseif tout
        st = navReset(st, now);
    end
    return
end
cmd = arliss_navSteerCmd(st.navAvgLat, st.navAvgLng, s.gpsValid, s.heading, P.GOAL_LAT, P.GOAL_LNG, P);
if now - st.navStartMs >= G.NAV_DRIVE_MS
    st = navReset(st, now);
end
end
