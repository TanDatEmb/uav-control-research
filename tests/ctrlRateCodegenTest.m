classdef ctrlRateCodegenTest < matlab.unittest.TestCase
    % ctrl.rateControl, rateControlInit and saturationFlags must be code-generable (Owner rule of 2026-12-19) and
    % the mex must match MATLAB: 1e-12 absolute (the integrator and filter accumulate over the sweep; a wrong clamp, filter
    % or saturation branch changes the result by >= 1e-3). verifyEqual with a tolerance fails on NaN.

    methods (TestClassSetup)
        function addFolders(testCase)
            root = fileparts(fileparts(mfilename("fullpath")));
            for folder = ["src", "config/ctrl"]
                testCase.applyFixture(matlab.unittest.fixtures.PathFixture(fullfile(root, folder)));
            end
            testCase.assumeTrue(license("test", "MATLAB_Coder") == 1 && ~isempty(which("codegen")), "MATLAB Coder needed");
        end
    end

    methods (TestMethodSetup)
        function useTemporaryFolder(testCase)
            fixture = testCase.applyFixture(matlab.unittest.fixtures.TemporaryFolderFixture);
            testCase.applyFixture(matlab.unittest.fixtures.CurrentFolderFixture(fixture.Folder));
        end
    end

    methods (Test)
        function rateControlAndInitGenerateAndMatchMatlab(testCase)
            p = px4_default_gains().px4_default_gains;
            p.MC_RR_INT_LIM = 0.02; p.MC_PR_INT_LIM = 0.02; p.MC_YR_INT_LIM = 0.02;   % small limits: the sweep reaches them
            s0 = ctrl.rateControlInit(p);
            codegen("-config:mex", "ctrl.rateControlInit", "-args", {p}, "-o", "initMex");
            codegen("-config:mex", "ctrl.rateControl", "-args", {zeros(3, 1), zeros(3, 1), zeros(3, 1), true, false(3, 1), false(3, 1), s0, p, 0.002}, "-o", "rateMex");
            testCase.addTeardown(@() clear("initMex", "rateMex"));
            testCase.verifyEqual(initMex(p), s0);

            sM = s0; sC = s0;
            reached = false;   % the sweep also covers the frozen (landed) and saturation branches
            for k = 1:1500
                t = k * 0.002;
                sp = [1.5 * sin(2 * t); -1.2 * sin(3 * t + 1); 0.8 * sign(sin(t))];
                rates = [0.3 * cos(t); 0.2; -0.1 * t];
                accel = [5 * sin(7 * t); 0; -2];
                landed = k > 1200 && k <= 1300;
                satPos = [k > 400 && k < 500; false; k > 900];
                satNeg = [false; k > 600 && k < 700; false];
                [tM, sM] = ctrl.rateControl(sp, rates, accel, landed, satPos, satNeg, sM, p, 0.002);
                [tC, sC] = rateMex(sp, rates, accel, landed, satPos, satNeg, sC, p, 0.002);
                testCase.verifyEqual(tC, tM, "AbsTol", 1e-12);
                testCase.verifyEqual(sC.rate_int, sM.rate_int, "AbsTol", 1e-12);
                testCase.verifyEqual(sC.yaw_torque_filtered, sM.yaw_torque_filtered, "AbsTol", 1e-12);
                reached = reached || any(abs(sM.rate_int) == 0.02);
            end
            testCase.verifyTrue(reached, "the sweep reaches the integrator limit");
            [~, sC] = rateMex([1; 1; 1], zeros(3, 1), zeros(3, 1), false, false(3, 1), false(3, 1), s0, p, 1e-6);   % dt clamp
            [~, sM] = ctrl.rateControl([1; 1; 1], zeros(3, 1), zeros(3, 1), false, false(3, 1), false(3, 1), s0, p, 1e-6);
            testCase.verifyEqual(sC.rate_int, sM.rate_int, "AbsTol", 1e-15);
        end

        function saturationFlagsGenerateAndMatchMatlab(testCase)
            codegen("-config:mex", "ctrl.saturationFlags", "-args", {zeros(3, 1), true}, "-o", "flagsMex");
            testCase.addTeardown(@() clear("flagsMex"));
            for u = {[0.2; -0.3; 0], [1e-8; -1e-8; 0], [0; 0; 5]}
                for achieved = [true false]
                    [pM, nM] = ctrl.saturationFlags(u{1}, achieved);
                    [pC, nC] = flagsMex(u{1}, achieved);
                    testCase.verifyEqual(pC, pM);
                    testCase.verifyEqual(nC, nM);
                end
            end
            [pC, nC] = flagsMex([0.2; -0.3; 0], false);
            testCase.verifyEqual([pC; nC], [true; false; false; false; true; false]);
        end
    end
end
