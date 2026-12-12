function tests = test_flight_deriv
%TEST_FLIGHT_DERIV 段階⑥：空中は降下の式、地面の上は今までの走行の式
tests = functiontests(localfunctions);
end

function setupOnce(tc)
tc.TestData.P = arliss_params();
tc.TestData.M = arliss_motor_consts(tc.TestData.P.motor);
tc.TestData.Ds = arliss_descent_set(1, 1, 11.05);
end

function testOnGroundIsExactlyOldPlant(tc)
% 高さ 0：今までの式とまったく同じ値（走行の結果を変えない）
d = tc.TestData; x = [-1500; 800; 120; 3.1; 2.7];
for gm = 0:1
    [dx, dh] = arliss_flight_deriv(x, 0, 200, 180, d.P, d.M, gm, d.Ds);
    verifyTrue(tc, isequal(dx, arliss_plant_deriv(x, 200, 180, d.P, d.M, gm)));
    verifyEqual(tc, dh, 0);
end
end

function testInAirIgnoresMotors(tc)
% 空中：モーターを回しても車輪・向きは変わらない。位置は風、高さは下がる
d = tc.TestData; x = [-1500; 800; 120; 0; 0];
[dx, dh] = arliss_flight_deriv(x, 1000, 255, 255, d.P, d.M, 1, d.Ds);
w = arliss_descent_deriv(1000, d.Ds);
verifyEqual(tc, dx, [w(1); w(2); 0; 0; 0]);
verifyEqual(tc, dh, w(3));
verifyLessThan(tc, dh, -4);
end

function testBelowGroundStaysPut(tc)
% 刻みのぶんだけ地面の下に行っても、沈み続けない（走行の式になる）
d = tc.TestData; x = [-1500; 800; 120; 0; 0];
[dx, dh] = arliss_flight_deriv(x, -0.004, 0, 0, d.P, d.M, 0, d.Ds);
verifyEqual(tc, dh, 0);
verifyTrue(tc, isequal(dx, arliss_plant_deriv(x, 0, 0, d.P, d.M, 0)));
end
