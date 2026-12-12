function tests = test_fsw_flight
%TEST_FSW_FLIGHT 段階⑥：WAIT(0)・DESCENT(1)・DEPLOY(2)。本番どおりタイマーだけで進む
tests = functiontests(localfunctions);
end

function testFlightTimersMatchLog(tc)
% 本番どおりの時計：WAIT に入ったのが 3.7 秒 → phase 1 が 8403.7、phase 2 が 9003.7、phase 3 が 9012.7 秒（1 回目のログ）
P = arliss_params(); st = arliss_fsw_init(3700, 0);
[tPhase, tN] = stepThrough(st, P, 8390000, 9020000);      % WAIT の終わりの少し前から回す（待つだけの区間は省く）
verifyEqual(tc, tPhase, [8403700 9003700 9012700], 'AbsTol', 40);   % 11 ms 刻みのぶん、切り替わるたびに最大 11 ms 遅れる
verifyEqual(tc, tN, [9006700 9009700 9012700], 'AbsTol', 40);   % 1 本目 ON、1 本目 OFF ＝ 2 本目 ON、2 本目 OFF
end

function testMotorsOffUntilEscape(tc)
% phase 0〜2 の間はモーター停止。ESCAPE に入った次のループから前進
P = arliss_params_flight(arliss_params(), 1); st = arliss_fsw_init(0, 0); s = sens();
t = 510000; cmds = zeros(0, 2);
while t < 541000
    [st, o] = arliss_fsw_step(st, s, t, P);
    if o.phase <= 2, verifyEqual(tc, [o.motorCmd o.pwmL o.pwmR], [0 0 0]); end
    if o.phase == 3, cmds(end+1, :) = [t o.motorCmd]; end %#ok<AGROW>
    t = t + 11;
end
verifyEqual(tc, cmds(1, 2), 0);          % 入った周期は STOP
verifyTrue(tc, all(cmds(2:end, 2) == 1));
end

function testShortModeTimers(tc)
% 短縮の設定：phase 1 が 520 秒、phase 2 が 530 秒、phase 3 が 539 秒
P = arliss_params_flight(arliss_params(), 1); st = arliss_fsw_init(0, 0);
tPhase = stepThrough(st, P, 510000, 545000);
verifyEqual(tc, tPhase, [520000 530000 539000], 'AbsTol', 40);
end

function testOtherModesKeepConfigTimers(tc)
% flightMode 0・2 は config.h の値のまま
P = arliss_params();
for fm = [0 2]
    Q = arliss_params_flight(P, fm);
    verifyEqual(tc, [Q.WAIT_FORCE_EXIT_MS Q.LANDING_FORCE_TIMEOUT_MS], [8400000 600000]);
end
verifyEqual(tc, [P.NICHROME_INTERVAL_MS P.NICHROME_RUN_MS], [3000 3000]);
end

function testStartPhase3StillDefault(tc)
% 何も指定しなければ今までどおり ESCAPE から。ニクロムの出力は 0
P = arliss_params(); st = arliss_fsw_init(0);
verifyEqual(tc, st.phase, 3);
[~, o] = arliss_fsw_step(st, sens(), 0, P);
verifyEqual(tc, [o.phase o.motorCmd o.nichrome1On o.nichrome2On], [3 1 0 0]);
end

function s = sens()
s = struct('lat', 40.889, 'lng', -119.099, 'gpsValid', true, 'heading', 0, 'gyroZ', 0);
end

function [tPhase, tN] = stepThrough(st, P, t0, t1)
% 11 ms ごとに回して、フェーズが変わった時刻と、ニクロムの通電が変わった時刻を集める
s = sens(); tPhase = []; tN = []; ph = st.phase; n = [0 0]; t = t0;
while t <= t1
    [st, o] = arliss_fsw_step(st, s, t, P);
    if o.phase ~= ph, tPhase(end+1) = t; ph = o.phase; end %#ok<AGROW>
    m = [o.nichrome1On o.nichrome2On];
    if ~isequal(m, n), tN(end+1) = t; n = m; end %#ok<AGROW>
    t = t + 11;
end
end
