function st = arliss_fsw_init(tMs, startPhase)
%ARLISS_FSW_INIT フライトソフトの内部状態（既定は ESCAPE から開始）
%  startPhase: 3（既定）/ 5 = GOAL_APPROACH の onEnter から始める（段階④）/ 0 = WAIT から始める（段階⑥）
%#codegen
if nargin < 2, startPhase = 3; end
st.phase        = 3;      % ESCAPE
st.phaseStartMs = tMs;
st.nearActive   = false;  % phase_gnss_run.cpp: 3 m 以内の継続計測中か
st.nearStartMs  = 0;
% 定期較正シーケンス（9/16 以降の phase_gnss_run.cpp）
st.calibState    = 0;     % 0 DRIVING, 1 REINIT, 2 GYRO, 3 TURNING, 4 BACKING
st.calibStateMs  = tMs;
st.turnDir       = 0;     % 0 右回り, 1 左回り
st.turnDoneCount = 0;
st.turnAccumDeg  = 0;
st.turnLastMs    = tMs;
st.turnStartMs   = tMs;
% 段階④ GOAL_APPROACH（phase_goal_approach.cpp）
st = arliss_goal_approach_init(st, tMs);
st.sweepReqCount = 0;
st.goalDone      = 0;
% 段階⑥ DEPLOY（phase_deploy.cpp）
st.fireCount  = 0;        % 通電を始めたニクロム線の本数
st.lastFireMs = tMs;
st.nichrome   = 0;        % 今通電している線（0 = なし、1 = 1 本目、2 = 2 本目）
if startPhase == 5
    st.phase = 5;
elseif startPhase == 0
    st.phase = 0;
end
end
