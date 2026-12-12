classdef test_cam_render < matlab.unittest.TestCase
    % 段階④ Task 2: 3D カメラ・露光・赤判定（V17〜V20, Review 1〜3）
    properties
        C
        sunBack = [180 40];   % 南、高度 40°（コーンの南から北を見ると背中側）
    end
    methods (TestClassSetup)
        function setup(tc)
            run(fullfile(fileparts(fileparts(mfilename('fullpath'))),'startup.m'));
            tc.C = arliss_cam_params();
        end
    end
    methods
        function [raw, img] = shoot(tc, pose, sun, aec, C)
            if nargin < 5, C = tc.C; end
            L = arliss_cam_render(pose, sun, C);
            img = arliss_cam_expose(L, aec, 1, sun, pose, C);
            raw = arliss_cam_to_raw(img);
        end
        function m = sweepMax(tc, pose, sun)
            C = tc.C; L = arliss_cam_render(pose, sun, C);
            aecs = [C.exposures arliss_cam_auto_aec(L, C)];
            m = 0;
            for a = aecs
                raw = arliss_cam_to_raw(arliss_cam_expose(L, a, 1, sun, pose, C));
                m = max(m, arliss_cam_detect(raw, 1, C));
            end
        end
    end
    methods (Test)
        function uprightSkyOnTop(tc)
            [raw, img] = tc.shoot([0 -3 0], tc.sunBack, 3);
            tc.verifyEqual(size(img), [160 120 3]);
            tc.verifyEqual(size(raw), [120 160 3]);
            top = double(squeeze(img(1,:,:))); bot = double(squeeze(img(end,:,:)));
            tc.verifyGreaterThan(mean(top(:,3)) - mean(top(:,1)), 0);     % 空は青み
            tc.verifyLessThan(mean(bot(:,3)) - mean(bot(:,1)), 0);        % 地面は赤み
            tc.verifyEqual(raw(:,1,:), reshape(img(1,end:-1:1,:), [120 1 3]));   % 生の 1 列目 = 空
        end
        function areaMatchesGeometry(tc)
            C = tc.C; raw = tc.shoot([0 -3 0], tc.sunBack, 3);
            [ratio, flag, cx] = arliss_cam_detect(raw, 1, C);
            fx = (120/2)/tand(C.cam.hfovUprightDeg/2); fy = (160/2)/tand(C.cam.vfovUprightDeg/2);
            areaPx = 0.5 * (2*C.cone.R*fx/3) * (C.cone.H*fy/3);
            tc.verifyEqual(ratio, 100*areaPx/(160*120), 'RelTol', 0.10);
            tc.verifyTrue(logical(flag));
            tc.verifyLessThan(abs(cx), 0.05);
        end
        function leftRightSign(tc)
            [~, ~, cxL] = arliss_cam_detect(tc.shoot([0 -3 8], tc.sunBack, 3), 1, tc.C);
            [~, ~, cxR] = arliss_cam_detect(tc.shoot([0 -3 -8], tc.sunBack, 3), 1, tc.C);
            tc.verifyLessThan(cxL, -0.05);
            tc.verifyGreaterThan(cxR, 0.05);
        end
        function rawModeIsVertical(tc)
            C = tc.C;
            [~, ~, a] = arliss_cam_detect(tc.shoot([0 -3 8], tc.sunBack, 3), 2, C);
            [~, ~, b] = arliss_cam_detect(tc.shoot([0 -3 -8], tc.sunBack, 3), 2, C);
            tc.verifyLessThan(abs(a - b), 0.05);
            C2 = C; C2.cam.height = 0.45;
            [~, ~, c] = arliss_cam_detect(tc.shoot([0 -3 0], tc.sunBack, 3, C2), 2, C2);
            [~, ~, d] = arliss_cam_detect(tc.shoot([0 -3 0], tc.sunBack, 3), 2, C);
            tc.verifyGreaterThan(abs(c - d), 0.05);
        end
        function whiteoutLowersRed(tc)
            C = tc.C; aecs = [1 3 6 12 29 60 120 300 600 1200];
            r = zeros(size(aecs));
            for i = 1:numel(aecs), r(i) = arliss_cam_detect(tc.shoot([0 -3 0], tc.sunBack, aecs(i)), 1, C); end
            tc.verifyGreaterThan(max(r), r(end));
            mask = arliss_cam_isred(tc.shoot([0 -3 0], tc.sunBack, 3), C);
            [~, img] = tc.shoot([0 -3 0], tc.sunBack, 1200);
            raw = arliss_cam_to_raw(img);
            white = all(raw == 255, 3);
            tc.verifyGreaterThan(mean(white(mask)), 0.5);
        end
        function coneTypesRender(tc)
            C = tc.C; r1 = arliss_cam_detect(tc.shoot([0 -3 0], tc.sunBack, 3), 1, C);
            C.cone.type = 2; r2 = arliss_cam_detect(tc.shoot([0 -3 0], tc.sunBack, 3, C), 1, C);
            C.cone.type = 3; r3 = arliss_cam_detect(tc.shoot([0 -3 0], tc.sunBack, 3, C), 1, C);
            tc.verifyLessThan(r2, r1);
            tc.verifyTrue(isfinite(r3));
        end
        function edgeAndNearAndFar(tc)
            C = tc.C;
            [r, ~, cx] = arliss_cam_detect(tc.shoot([0 -0.35 0], tc.sunBack, 3), 1, C);
            tc.verifyGreaterThan(r, 20); tc.verifyTrue(isfinite(cx));
            [r, f, cx] = arliss_cam_detect(tc.shoot([0 -10 0], tc.sunBack, 3), 1, C);
            tc.verifyTrue(isfinite(r)); tc.verifyEqual(double(f) + 0*cx, double(r >= 0.5));
            [r, ~, cx] = arliss_cam_detect(tc.shoot([0 -3 30], tc.sunBack, 3), 1, C);
            tc.verifyTrue(isfinite(r) && isfinite(cx));
            [r, ~, cx] = arliss_cam_detect(tc.shoot([0 -40 0], tc.sunBack, 3), 1, C);
            tc.verifyEqual(cx, 0 * (r == 0) + cx * (r > 0));
        end
        function sunInFrameFinite(tc)
            for sun = [0 10; 0 -5; 0 0.1]'
                L = arliss_cam_render([0 -3 0], sun', tc.C);
                tc.verifyTrue(all(isfinite(L(:))));
                img = arliss_cam_expose(L, 6, 1, sun', [0 -3 0], tc.C);
                tc.verifyClass(img, 'uint8');
            end
        end
        function isredMatchesCpp(tc)
            C = tc.C;
            % 手で C++ の isRedPixel を追った値（RGB565 で量子化した後の値で判定）
            px  = uint8([200 30 30; 200 30 60; 200 60 30; 200 30 90; 255 255 255; 120 110 110; 200 190 180; 0 0 0]);
            exp = logical([1 1 1 0 0 0 0 0]);   % 200,30,90 → hue 約 337° で範囲外、120,110,110 → 彩度 < 0.2
            got = arliss_cam_isred(reshape(px, [8 1 3]), C);
            tc.verifyEqual(got(:)', exp);
        end
        function decimationClose(tc)
            C = tc.C;
            root = fullfile(getenv('USERPROFILE'), 'ARS-main', 'tests', 'ConeFieldTuner', 'ARLISS_0914');
            tc.assumeTrue(isfolder(root), 'ゴール前の写真（ARS-main）が無いので飛ばす');
            f = {'20260914_090924_aec1-12x9_g1-1x1\shot_06_aec0006_g01.jpg', ...
                 '20260914_013813_aec1-12x9_g1-1x1\shot_03_aec0003_g01.jpg', ...
                 '20260914_091202_aec1-12x9_g1-1x1\shot_09_aec0012_g01.jpg'};
            for i = 1:numel(f)
                I = imread(fullfile(root, f{i}));
                full = 100*mean(arliss_cam_isred(I, C), 'all');
                small = arliss_cam_detect(I(1:4:end, 1:4:end, :), 2, C);
                tc.verifyEqual(small, full, 'AbsTol', 0.3, f{i});
            end
        end
        function haloRedWhenSunInFrame(tc)
            % 太陽の輪（写真 2026-09-14）：コーンが写っていなくても、暗い露光で赤と判定される画素が出る
            pose = [0 -8 180]; sun = [180 10];                     % コーンに背を向け、太陽を正面 10° に
            L = arliss_cam_render(pose, sun, tc.C);
            raw = arliss_cam_to_raw(arliss_cam_expose(L, 1, 1, sun, pose, tc.C));
            tc.verifyGreaterThan(arliss_cam_detect(raw, 1, tc.C), 0.1);   % Pico が走り出す 0.1% を超える
        end
        function noHaloWhenSunAboveFrame(tc)
            pose = [0 -8 180]; sun = [180 30];                     % 太陽は画面の上（縦の半画角 18.4°）
            tc.verifyEqual(tc.sweepMax(pose, sun), 0);
        end
    end
end
