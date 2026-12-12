function st = arliss_goal_approach_init(st, tMs)
%ARLISS_GOAL_APPROACH_INIT PhaseGoalApproach::onEnter の写し
%  カメラ電源 ON 直後は ESP32 の起動時 SWEEP の完了（SWD）と新しい RED 行を待つ（要求は送らない）
%#codegen
st.gState        = 0;      % 0 DETECT, 1 ROTATE, 2 DRIVE, 3 GNSS, 4 CHARGE, 5 CONTACT_CHECK
st.rotCount      = 0;
st.gTurnTarget   = 45;
st.gTurnLeft     = false;
st.gTurnAccum    = 0;
st.gRotateStartMs = tMs;
st.gStampMs      = tMs;
st.gLastRunMs    = tMs;
st.gContact      = false;
st.gWaiting      = true;
st.gGotDone      = false;
st.gWaitStartMs  = -1;     % -1 = 次の run() で now に初期化
st.gSeqAtStart   = 0;
st.gSwdSeen      = 0;      % camTakeSweepDone() で受け取った SWD の数
st.gAfter        = 0;
st.gPulseCmd     = 0;
st.gPulseMs      = 0;
% NavigationPlus
st.navState      = 0;      % 0 SAMPLING, 1 DRIVING
st.navStartMs    = tMs;
st.navSumLat     = 0;
st.navSumLng     = 0;
st.navN          = 0;
st.navHaveLast   = false;
st.navLastLat    = 0;
st.navLastLng    = 0;
st.navAvgLat     = 0;
st.navAvgLng     = 0;
end
