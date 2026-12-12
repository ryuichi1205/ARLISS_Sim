function [sigma, tau] = fit_gnss_noise(folder)
%FIT_GNSS_NOISE 現地の静止 GNSS データ（east_m, north_m）から誤差の σ[m] と相関時間 τ[s]
%  各ファイルで: 測位が変わった行だけを使い平均を引く → σ = 東西・南北の標準偏差の平均、
%  τ = 自己相関が 1/e を下回る最初のラグ（1 s 間隔に並べ直して計算）。全ファイルの平均を返す。
if nargin < 1, folder = fullfile(getenv('USERPROFILE'), 'ARS-main', 'gnss_field_data_recovered'); end
f = dir(fullfile(folder, '*.csv'));
S = zeros(numel(f),1); Tau = zeros(numel(f),1);
for k = 1:numel(f)
    T = readtable(fullfile(folder, f(k).name), 'TextType', 'string');
    T = T(~isnan(T.east_m) & T.num_sv > 0, :);
    keep = [true; diff(T.east_m) ~= 0 | diff(T.north_m) ~= 0];
    T = T(keep, :);
    t = seconds(datetime(T.received_at, 'InputFormat', 'yyyy-MM-dd''T''HH:mm:ss.SSSSSSXXX', 'TimeZone', 'UTC') ...
                - datetime(T.received_at(1), 'InputFormat', 'yyyy-MM-dd''T''HH:mm:ss.SSSSSSXXX', 'TimeZone', 'UTC'));
    tg = (0:floor(t(end)))';
    e = interp1(t, T.east_m - mean(T.east_m), tg, 'previous', 'extrap');
    n = interp1(t, T.north_m - mean(T.north_m), tg, 'previous', 'extrap');
    S(k) = (std(e) + std(n)) / 2;
    Tau(k) = (lag1e(e) + lag1e(n)) / 2;
    fprintf('%-20s  n=%4d  dur=%5.0f s  sigma=%.2f m  tau=%.0f s\n', f(k).name, height(T), t(end), S(k), Tau(k));
end
sigma = mean(S); tau = mean(Tau);
fprintf('=> sigma = %.2f m, tau = %.0f s\n', sigma, tau);
end
function L = lag1e(x)
x = x - mean(x); n = numel(x); c0 = sum(x.^2);
L = n - 1;
for k = 1:n-1
    if sum(x(1:end-k).*x(1+k:end)) / c0 < exp(-1), L = k; return; end
end
end
