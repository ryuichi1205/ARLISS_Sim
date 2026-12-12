function extract_flight1(csvPath)
%EXTRACT_FLIGHT1 本番1回目SDログから走行区間(phase>=3)を切り出して data/flight1_run.mat に保存
if nargin < 1, csvPath = fullfile(getenv('USERPROFILE'), 'Downloads', '1回目本番.CSV'); end
opts = detectImportOptions(csvPath);
opts.SelectedVariableNames = {'timeMs','phase','lat','lng','heading','gyroZ','motorCmd'};
T = readtable(csvPath, opts);
L = T(T.phase >= 3, :);

% ESCAPE 区間（10秒前進）は GNSS の移動が約2 m しかなく方位が決まらないため、
% 初期の向きは BNO055 heading（磁北）が最初に有効（非0）になった値＋偏角で真方位にする。
% （本番1回目は ESCAPE 中の heading がずっと 0 だった）
% （成果報告書: 走行開始〜約1.5分は heading と GNSS 進行方位の差が約5°以内）
E = L(L.phase == 3 & L.lat ~= 0, :);
init.t0Ms = L.timeMs(1);
init.lat0 = E.lat(1);
init.lng0 = E.lng(1);
P = arliss_params();
h1 = L.heading(find(L.heading ~= 0, 1));
init.psi0_deg = mod(h1 + P.declination_deg, 360);
dN = (E.lat(end) - E.lat(1)) * pi/180 * 6371000;
dE = (E.lng(end) - E.lng(1)) * pi/180 * 6371000 * cosd(E.lat(1));
init.escapeDist_m = hypot(dE, dN);

save(fullfile(arliss_root(),'data','flight1_run.mat'), 'L', 'init');
fprintf('saved %d rows; start (%.6f, %.6f) psi0=%.1f deg, escape %.1f m\n', ...
    height(L), init.lat0, init.lng0, init.psi0_deg, init.escapeDist_m);
end
