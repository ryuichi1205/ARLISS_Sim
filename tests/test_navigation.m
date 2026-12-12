classdef test_navigation < matlab.unittest.TestCase
    methods (TestClassSetup)
        function addPaths(~)
            run(fullfile(fileparts(fileparts(mfilename('fullpath'))),'startup.m'));
        end
    end
    methods (Test)
        function wrap180Boundaries(tc)
            tc.verifyEqual(arliss_wrap180(190), -170);
            tc.verifyEqual(arliss_wrap180(-190), 170);
            tc.verifyEqual(arliss_wrap180(180), 180);   % while(a>180) なので 180 はそのまま
            tc.verifyEqual(arliss_wrap180(-180), -180);
            tc.verifyEqual(arliss_wrap180(725), 5);
        end
        function bearingAndDistanceDueNorth(tc)
            tc.verifyEqual(arliss_bearingDeg(40,-119,40.0001,-119), 0, 'AbsTol', 1e-6);
            tc.verifyEqual(arliss_distanceM(40,-119,40.0001,-119), 11.12, 'AbsTol', 0.01);
        end
        function bearingDueWestIs270(tc)
            tc.verifyEqual(arliss_bearingDeg(40,-119,40,-119.001), 270, 'AbsTol', 0.01);
        end
        function gpsInvalidStopsFirst(tc)
            P = arliss_params();
            [lat,lng,h] = tc.setup(P, 50);
            cmd = arliss_navSteerCmd(lat,lng,false,h,P.GOAL_LAT,P.GOAL_LNG,P);
            tc.verifyEqual(cmd, 0);
        end
        function deadbandBoundary(tc)
            P = arliss_params();
            [lat,lng,h] = tc.setup(P, 9);
            [cmd,d] = arliss_navSteerCmd(lat,lng,true,h,P.GOAL_LAT,P.GOAL_LNG,P);
            tc.verifyEqual(d, 9, 'AbsTol', 1e-9);
            tc.verifyEqual(cmd, 1);           % ちょうど +9 は FORWARD
            [lat,lng,h] = tc.setup(P, 9.01);
            tc.verifyEqual(arliss_navSteerCmd(lat,lng,true,h,P.GOAL_LAT,P.GOAL_LNG,P), 4);  % RIGHT
            [lat,lng,h] = tc.setup(P, -9.01);
            tc.verifyEqual(arliss_navSteerCmd(lat,lng,true,h,P.GOAL_LAT,P.GOAL_LNG,P), 3);  % LEFT
        end
    end
    methods
        function [lat,lng,h] = setup(~, P, diffWanted)
            % ゴールから東へ約1 km の地点で、diff が diffWanted になる heading を作る
            lat = P.GOAL_LAT; lng = P.GOAL_LNG + 0.012;
            target = arliss_bearingDeg(lat,lng,P.GOAL_LAT,P.GOAL_LNG);
            h = target - P.HEADING_BIAS_CORRECTION_DEG - diffWanted;
        end
    end
end
