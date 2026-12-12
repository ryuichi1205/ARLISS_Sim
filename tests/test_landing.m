classdef test_landing < matlab.unittest.TestCase
    % 段階③ Task 1: 風→着地点→着地時の向き（V11・V12・V13）
    properties
        LP
        P
    end
    methods (TestClassSetup)
        function setup(tc)
            run(fullfile(fileparts(fileparts(mfilename('fullpath'))),'startup.m'));
            tc.LP = arliss_landing_params();
            tc.P  = arliss_params();
        end
    end
    methods (Test)
        function flight1LandingReproduced(tc)
            L = arliss_landing_point(11.05, [0.5 0.5 0], tc.LP);
            d = arliss_distanceM(L.lat, L.lng, 40.889813, -119.099471);
            tc.verifyLessThanOrEqual(d, 100);
        end
        function distanceToGoalAtEnds(tc)
            P = tc.P;
            L7  = arliss_landing_point(7.0,  [0.5 0.5 0], tc.LP);
            L15 = arliss_landing_point(15.0, [0.5 0.5 0], tc.LP);
            tc.verifyEqual(arliss_distanceM(L7.lat,  L7.lng,  P.GOAL_LAT, P.GOAL_LNG), 2800, 'AbsTol', 200);
            tc.verifyEqual(arliss_distanceM(L15.lat, L15.lng, P.GOAL_LAT, P.GOAL_LNG), 7800, 'AbsTol', 200);
        end
        function windBaseClampsOutside(tc)
            tc.verifyEqual(arliss_wind_base(6.0,   tc.LP), 2.0,  'AbsTol', 1e-12);
            tc.verifyEqual(arliss_wind_base(16.0,  tc.LP), 14.0, 'AbsTol', 1e-12);
            tc.verifyEqual(arliss_wind_base(11.05, tc.LP), 5.6,  'AbsTol', 1e-12);
        end
        function randomRanges(tc)
            for s = 1:200
                L = arliss_landing_draw(9.5, s, tc.LP);
                r = L.windSpeed / arliss_wind_base(9.5, tc.LP);
                tc.verifyGreaterThanOrEqual(r, 0.8 - 1e-12); tc.verifyLessThanOrEqual(r, 1.2 + 1e-12);
                tc.verifyGreaterThanOrEqual(L.windToDeg, 22 - 1e-12); tc.verifyLessThanOrEqual(L.windToDeg, 82 + 1e-12);
                tc.verifyGreaterThanOrEqual(L.psi0, 0); tc.verifyLessThan(L.psi0, 360);
            end
        end
        function seedReproducible(tc)
            a = arliss_landing_draw(13, 1, tc.LP); b = arliss_landing_draw(13, 1, tc.LP);
            c = arliss_landing_draw(13, 2, tc.LP);
            tc.verifyEqual([a.lat a.lng a.psi0], [b.lat b.lng b.psi0]);
            tc.verifyNotEqual([a.lat a.lng a.psi0], [c.lat c.lng c.psi0]);
        end
    end
end
