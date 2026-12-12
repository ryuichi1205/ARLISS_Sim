classdef test_cam_sun < matlab.unittest.TestCase
    % 段階④ Task 1: 太陽の位置（V16）とカメラの定数
    methods (TestClassSetup)
        function setup(~)
            run(fullfile(fileparts(fileparts(mfilename('fullpath'))),'startup.m'));
        end
    end
    methods (Test)
        function solarNoon(tc)
            P = arliss_params();
            % 2026-09-14 の南中：経度 -119.15 → 12:00+7h56.6m − 均時差(約 4.6 分) ≈ 19:52 UTC
            t = datenum(2026,9,14,19,52,0);
            [az, el] = arliss_sun_pos(t, P.GOAL_LAT, P.GOAL_LNG);
            decl = 23.44*sind(360/365*(257-81));   % 9/14 = 257 日目
            tc.verifyEqual(az, 180, 'AbsTol', 1.5);
            tc.verifyEqual(el, 90 - P.GOAL_LAT + decl, 'AbsTol', 0.6);
        end
        function matchesMichalsky(tc)
            P = arliss_params();
            for h = [15 17 19 21 23 25]   % UTC（25 = 翌 01 時）
                t = datenum(2026,9,14,h,10,0);
                [az, el] = arliss_sun_pos(t, P.GOAL_LAT, P.GOAL_LNG);
                [az2, el2] = michalsky(t, P.GOAL_LAT, P.GOAL_LNG);
                tc.verifyEqual(el, el2, 'AbsTol', 0.5, sprintf('el h=%d', h));
                tc.verifyLessThan(abs(mod(az - az2 + 180, 360) - 180), 0.5, sprintf('az h=%d', h));
            end
        end
        function nightIsNegative(tc)
            P = arliss_params();
            [~, el] = arliss_sun_pos(datenum(2026,9,14,7,0,0), P.GOAL_LAT, P.GOAL_LNG);
            tc.verifyLessThan(el, 0);
        end
        function paramsShapes(tc)
            C = arliss_cam_params();
            tc.verifyEqual(C.cone.H, 0.5); tc.verifyEqual(C.cone.R, 0.15);
            tc.verifyEqual(numel(C.exposures), 5);
            tc.verifyTrue(C.cam.W == 160 && C.cam.H == 120);
            tc.verifyEqual(C.cam.height, 0.125);
        end
    end
end

function [az, el] = michalsky(t, lat, lng)
% Michalsky (1988) "The Astronomical Almanac's algorithm..." 簡易版（参照用）
jd = t + 1721058.5;               % datenum → ユリウス日
n = jd - 2451545.0;
L = mod(280.460 + 0.9856474*n, 360);
g = mod(357.528 + 0.9856003*n, 360);
lam = L + 1.915*sind(g) + 0.020*sind(2*g);
ep = 23.439 - 0.0000004*n;
ra = atan2d(cosd(ep)*sind(lam), cosd(lam));
dec = asind(sind(ep)*sind(lam));
gmst = mod(6.697375 + 0.0657098242*n + 24*(jd - floor(jd - 0.5) - 0.5), 24);
lmst = mod(gmst + lng/15, 24);
ha = mod(lmst*15 - ra + 180, 360) - 180;
el = asind(sind(dec)*sind(lat) + cosd(dec)*cosd(lat)*cosd(ha));
az = mod(atan2d(-sind(ha), tand(dec)*cosd(lat) - sind(lat)*cosd(ha)), 360);
end
