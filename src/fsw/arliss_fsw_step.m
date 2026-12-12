function [st, out] = arliss_fsw_step(st, sens, tMs, P, camLine)
%ARLISS_FSW_STEP フライトソフトの1ループ（auto.cpp の run → isDone → enterPhase の写し）
%  ESCAPE(3) → GNSS_RUN(4) → GOAL_APPROACH(5、段階④：arliss_goal_approach_step)
%  段階⑥：WAIT(0) → DESCENT(1) → DEPLOY(2) → ESCAPE。本番のファームウェアと同じく時間切れだけで進む（センサーは見ない）
%  camLine: ESP32 の最新の RED 行 [ratio flag coneX aec frameCount swdCount]（省略時は赤 0）
%  P.calib.ENABLED = false：本番1回目（7c5332c）と同じ。true：9/16 以降の定期較正シーケンス入り
%  sens: lat, lng, gpsValid, heading, gyroZ
%#codegen
if nargin < 5, camLine = [0 0 0 -1 0 0]; end
elapsed = tMs - st.phaseStartMs;
cmd = 0; diff = 0; pulse = false;
next = st.phase;

switch st.phase
    case 0   % WAIT（phase_wait.cpp）：放出の判定はコメントアウトされている。時間切れだけ
        if elapsed >= P.WAIT_FORCE_EXIT_MS
            next = 1;
        end
    case 1   % DESCENT（phase_descent.cpp）：着地の判定はコメントアウトされている。時間切れだけ
        if elapsed >= P.LANDING_FORCE_TIMEOUT_MS
            next = 2;
        end
    case 2   % DEPLOY（phase_deploy.cpp）：ニクロム線 2 本を順に通電。deployFire はほかの線を切ってから入れる
        if st.fireCount < 2
            if tMs - st.lastFireMs >= P.NICHROME_INTERVAL_MS
                st.fireCount  = st.fireCount + 1;
                st.nichrome   = st.fireCount;
                st.lastFireMs = tMs;
            end
        elseif tMs - st.lastFireMs >= P.NICHROME_RUN_MS
            st.nichrome = 0;             % deployStopAll
            next = 3;
        end
    case 3   % ESCAPE: 前進し続け、ESCAPE_RUN_MS で GNSS_RUN へ
        cmd = 1;
        if elapsed >= P.ESCAPE_RUN_MS
            next = 4;
        end
    case 4   % GNSS_RUN
        % ---- run ----
        handled = false;
        if P.calib.ENABLED
            [st, cmd, handled, pulse] = calibRun(st, sens, tMs, P.calib);
        end
        if ~handled
            [cmd, diff] = arliss_navSteerCmd(sens.lat, sens.lng, sens.gpsValid, sens.heading, ...
                                             P.GOAL_LAT, P.GOAL_LNG, P);
        end
        % ---- isDone: 3 m 以内が GOAL_NEAR_CONFIRM_MS の間連続（時刻基準、較正中も判定） ----
        near = sens.gpsValid && ...
            arliss_distanceM(sens.lat, sens.lng, P.GOAL_LAT, P.GOAL_LNG) <= P.GOAL_SWITCH_DIST_M;
        if near
            if ~st.nearActive
                st.nearActive  = true;
                st.nearStartMs = tMs;
            end
            if tMs - st.nearStartMs >= P.GOAL_NEAR_CONFIRM_MS
                next = 5;
            end
        else
            st.nearActive = false;
        end
    otherwise  % GOAL_APPROACH
        [st, cmd, gd] = arliss_goal_approach_step(st, sens, camLine, tMs, P);
        st.goalDone = gd;
end

if next ~= st.phase          % enterPhase: 遷移時は必ず STOP、各フェーズの onEnter
    st.phase        = next;
    st.phaseStartMs = tMs;
    cmd = 0;
    if next == 2             % PhaseDeploy::onEnter
        st.fireCount  = 0;
        st.lastFireMs = tMs;
        st.nichrome   = 0;
    end
    if next == 4             % PhaseGnssRun::onEnter
        st.nearActive    = false;
        st.calibState    = 0;
        st.calibStateMs  = tMs;
        st.turnDir       = 0;
        st.turnDoneCount = 0;
        st.turnAccumDeg  = 0;
    end
    if next == 5             % PhaseGoalApproach::onEnter
        st = arliss_goal_approach_init(st, tMs);
    end
end

out.motorCmd    = cmd;
out.pwmL        = P.PWM(cmd+1, 1);
out.pwmR        = P.PWM(cmd+1, 2);
out.phase       = st.phase;
out.headingDiff = diff;
out.distToGoal  = arliss_distanceM(sens.lat, sens.lng, P.GOAL_LAT, P.GOAL_LNG);
out.reinitPulse = double(pulse);
out.calibState  = st.calibState;
out.goalState   = st.gState;
out.sweepReqCount = st.sweepReqCount;
out.goalDone    = st.goalDone;
out.nichrome1On = double(st.nichrome == 1);
out.nichrome2On = double(st.nichrome == 2);
end

function [st, cmd, handled, pulse] = calibRun(st, sens, now, C)
% PhaseGnssRun::run の較正部分。handled=false なら通常走行（navSteerCmd）へ
cmd = 0; handled = true; pulse = false;

% ---- DRIVING → REINIT/GYRO（同じループで次の if に落ちる） ----
if st.calibState == 0 && now - st.calibStateMs >= C.DRIVE_MS
    if C.REINIT_ENABLED
        st.calibState = 1;
        pulse = true;            % BNO055 再初期化の合図（heading モデルを引き直す）
    else
        st.calibState = 2;
    end
    st.calibStateMs = now;
end

% ---- REINIT: 実機は imuInit() で約 3.4 s ブロッキング → sim は STOP で留まる ----
if st.calibState == 1
    if now - st.calibStateMs >= C.REINIT_MS
        st.calibState   = 2;
        st.calibStateMs = now;
    end
    return
end

% ---- GYRO: 静止 ----
if st.calibState == 2
    if now - st.calibStateMs >= C.GYRO_MS
        st.calibState    = 3;
        st.turnDir       = 0;
        st.turnDoneCount = 0;
        st.turnAccumDeg  = 0;
        st.turnLastMs    = now;
        st.turnStartMs   = now;
    end
    return
end

% ---- TURNING: 右 COUNT 回 → 左 COUNT 回 ----
if st.calibState == 3
    if now - st.turnStartMs >= C.TURN_TIMEOUT_MS      % 回れない → 中断して走行へ
        st.calibState   = 0;
        st.calibStateMs = now;
        return
    end
    dt = (now - st.turnLastMs) / 1000;
    st.turnLastMs = now;
    st.turnAccumDeg = st.turnAccumDeg + abs(sens.gyroZ) * dt;
    if st.turnAccumDeg < C.TURN_DEG
        if st.turnDir == 0
            cmd = 5;             % MOTOR_PIVOT（右回り）
        else
            cmd = 9;             % MOTOR_PIVOT_LEFT
        end
        return
    end
    st.turnAccumDeg  = 0;
    st.turnDoneCount = st.turnDoneCount + 1;
    if st.turnDoneCount >= C.TURN_COUNT
        st.turnDoneCount = 0;
        if st.turnDir == 0
            st.turnDir = 1;
        else
            st.calibState   = 4;
            st.calibStateMs = now;
        end
    end
    st.turnStartMs = now;
    return                       % 1 回ごとの切れ目は STOP
end

% ---- BACKING: 後退 ----
if st.calibState == 4
    cmd = 2;
    if now - st.calibStateMs >= C.BACK_MS
        st.calibState   = 0;
        st.calibStateMs = now;
    end
    return
end

handled = false;                 % DRIVING
end
