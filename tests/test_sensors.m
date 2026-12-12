classdef test_sensors < matlab.unittest.TestCase
    properties
        P
    end
    methods (TestClassSetup)
        function setupOnce(tc)
            run(fullfile(fileparts(fileparts(mfilename('fullpath'))),'startup.m'));
            tc.P = arliss_params();
        end
    end
    methods (Test)
        function xy2latlngRoundTrip(tc)
            P = tc.P;
            [lat, lng] = arliss_xy2latlng(1000, -500, P);
            d = arliss_distanceM(lat, lng, P.GOAL_LAT, P.GOAL_LNG);
            tc.verifyEqual(d, hypot(1000,500), 'AbsTol', 0.05);
            tc.verifyEqual(arliss_bearingDeg(P.GOAL_LAT,P.GOAL_LNG,lat,lng), atan2d(1000,-500), 'AbsTol', 0.01);
        end
        function gnssUpdatesOncePerSecondAndHolds(tc)
            P = tc.P; P.gnss.sigma_m = 0;
            gs = arliss_gnss_init(); fixT = []; prev = [NaN NaN];
            for t = 0:11:2500
                [gs, m] = arliss_gnss_step(gs, t/100, 0, t, P, [0 0]);   % 0.01 m/ms で東へ移動
                if any([m.lat m.lng] ~= prev), fixT(end+1) = t; end %#ok<AGROW>
                prev = [m.lat m.lng];
                tc.verifyTrue(m.gpsValid);
            end
            tc.verifyEqual(fixT, [0 1001 2002]);   % 11 ms 刻みで最初に 1000 ms を越えた周期
            [lat, lng] = arliss_xy2latlng(2002/100, 0, P);
            tc.verifyEqual([m.lat m.lng], [lat lng], 'AbsTol', 1e-9);
        end
        function gnssNoiseStatistics(tc)
            P = tc.P; P.gnss.sigma_m = 1.5; P.gnss.tau_s = 30;
            rng(1); gs = arliss_gnss_init(); n = 100000; e = zeros(n,2);
            for k = 1:n
                [gs, ~] = arliss_gnss_step(gs, 0, 0, (k-1)*1000, P, randn(1,2));
                e(k,:) = [gs.ex gs.ey];
            end
            tc.verifyEqual(std(e(:,1)), 1.5, 'AbsTol', 0.15);
            tc.verifyEqual(std(e(:,2)), 1.5, 'AbsTol', 0.15);
        end
        function headingIdealIsMagnetic(tc)
            tc.verifyEqual(arliss_heading_ideal(0, tc.P), 347.15, 'AbsTol', 1e-9);
            tc.verifyEqual(arliss_heading_ideal(12.85, tc.P), 0, 'AbsTol', 1e-9);
        end
        function headingReplayWrapsThroughNorth(tc)
            h = arliss_heading_replay(50, [0 100], [359 1]);
            tc.verifyLessThan(min(abs(h - [0 360])), 1e-6);
            tc.verifyEqual(arliss_heading_replay(25, [0 100], [10 30]), 15, 'AbsTol', 1e-9);
            tc.verifyEqual(arliss_heading_replay(500, [0 100], [10 30]), 30, 'AbsTol', 1e-9);  % 範囲外は端の値
        end
    end
end
