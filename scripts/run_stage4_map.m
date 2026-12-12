function M = run_stage4_map(dists, relAz, hours)
%RUN_STAGE4_MAP 静止の見え方の地図（Q1a）：コーンを正面に見て SWEEP（6 通り）したときの最大赤%
%  dists : コーンまでの距離 [m]（既定 1:0.5:6）
%  relAz : 太陽の方位 − カメラの向き [deg]（0 = 逆光で太陽が正面、180 = 順光。既定 0:15:345）
%  hours : 現地時刻 [h]（既定 7:17）
%  M.red(h,d,a) 最大赤% / M.aec(h,d,a) 採用 aec（−1 自動）/ M.sun(h,:) [方位 高度]。太陽が沈んでいれば NaN
if nargin < 1 || isempty(dists), dists = 1:0.5:6; end
if nargin < 2 || isempty(relAz), relAz = 0:15:345; end
if nargin < 3 || isempty(hours), hours = 7:17; end
C = arliss_cam_params(); P = arliss_params();
M.dists = dists; M.relAz = relAz; M.hours = hours;
M.red = nan(numel(hours), numel(dists), numel(relAz)); M.aec = M.red; M.sun = nan(numel(hours), 2);
for h = 1:numel(hours)
    utc = datenum(C.date) + (hours(h) - C.utcOffsetH) / 24;
    [az, el] = arliss_sun_pos(utc, P.GOAL_LAT, P.GOAL_LNG);
    M.sun(h, :) = [az el];
    if el <= 0, continue; end
    for a = 1:numel(relAz)
        phi = az - relAz(a);                         % カメラの向き（真方位）
        for d = 1:numel(dists)
            pose = [-dists(d)*sind(phi) -dists(d)*cosd(phi) phi];
            [M.red(h, d, a), M.aec(h, d, a)] = sweepMax(pose, [az el], C);
        end
    end
end
end

function [best, aec] = sweepMax(pose, sun, C)
% selectBestExposure() と同じ：5 候補を順に、最後に自動。大きいものだけ更新
L = arliss_cam_render(pose, sun, C);
best = -1; aec = -1;
for k = 1:numel(C.exposures)
    r = arliss_cam_detect(arliss_cam_to_raw(arliss_cam_expose(L, C.exposures(k), 1, sun, pose, C)), 1, C);
    if r > best, best = r; aec = C.exposures(k); end
end
r = arliss_cam_detect(arliss_cam_to_raw(arliss_cam_expose(L, arliss_cam_auto_aec(L, C), 1, sun, pose, C)), 1, C);
if r > best, best = r; aec = -1; end
end
