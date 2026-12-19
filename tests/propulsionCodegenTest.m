classdef propulsionCodegenTest < matlab.unittest.TestCase
    % propulsion.motorStep and motorStepInit must be code-generable (the .slx calls them from a MATLAB Function
    % block; Owner rule of 2026-12-19). The mex runs the same algorithm in C, so it agrees with MATLAB to rounding:
    % 1e-9 rad/s on speeds up to 1000. The mex is also checked against closed forms, so a wrong constant would
    % fail here and not only in the MATLAB tests. Comparisons use verifyEqual with a tolerance, which fails on NaN
    % (max(abs(..)) would hide it). Error branches are tested in MATLAB only.

    methods (TestClassSetup)
        function addFolders(testCase)
            root = fileparts(fileparts(mfilename("fullpath")));
            for folder = ["src", "config/vehicle"]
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
        function motorStepGeneratesAndMatchesMatlab(testCase)
            p = propulsionCodegenTest.params();
            s0 = propulsion.motorStepInit(p, [150; 1000; 500; 500]);
            ref0 = [1000; 150; 500; 0];
            codegen("-config:mex", "propulsion.motorStep", "-args", {ref0, s0, p, 0.00025}, "-o", "motorStepMex");
            codegen("-config:mex", "propulsion.motorStepInit", "-args", {p, ones(4, 1)}, "-o", "motorStepInitMex");
            codegen("-config:mex", "propulsion.motorStepInit", "-args", {p}, "-o", "motorStepInit1Mex");
            testCase.addTeardown(@() clear("motorStepMex", "motorStepInitMex", "motorStepInit1Mex"));

            testCase.verifyEqual(motorStepInit1Mex(p).omega_rad_s, zeros(4, 1), "the one-argument form starts at rest");
            testCase.verifyEqual(motorStepInitMex(p, [150; 1000; 500; 500]), s0, "AbsTol", 0);
            sM = s0; sC = s0; hitMax = false(4, 1); hitMin = false(4, 1); moved = zeros(4, 1);
            for k = 1:700   % slow swings (157 ms period, far above the time constants): clamps at 0 and 1000
                ref = 500 + 1500 * sin(0.04 * k / 4 + [0; 1.5; 3; 4.5]);
                [oM, tM, sM] = propulsion.motorStep(ref, sM, p, 0.00025);
                [oC, tC, sC] = motorStepMex(ref, sC, p, 0.00025);
                testCase.verifyEqual(oC, oM, "AbsTol", 1e-9);
                testCase.verifyEqual(tC, tM, "AbsTol", 1e-9);
                testCase.verifyEqual(sC.omega_rad_s, sM.omega_rad_s, "AbsTol", 1e-9);
                hitMax = hitMax | oC == p.SIM_GZ_EC_MAX;
                hitMin = hitMin | oC == 0;
                moved = max(moved, abs(oC - s0.omega_rad_s));
            end
            testCase.verifyTrue(all(hitMax), "every rotor reached the upper clamp in the mex");
            testCase.verifyTrue(all(hitMin), "every rotor reached the lower clamp in the mex");
            testCase.verifyGreaterThan(moved, 100 * ones(4, 1), "all four rotors really moved");
        end

        function motorStepMexMatchesTheClosedForm(testCase)
            p = propulsionCodegenTest.params();
            s0 = propulsion.motorStepInit(p, [150; 1000; 500; 500]);
            codegen("-config:mex", "propulsion.motorStep", "-args", {[1000; 150; 500; 0], s0, p, 0.0125}, "-o", "motorStepOne");
            testCase.addTeardown(@() clear("motorStepOne"));

            [omega, thrust, ~] = motorStepOne([1000; 150; 500; 0], s0, p, 0.0125);   % one tau_up for the first rotor
            testCase.verifyEqual(omega, [1000 - 850 * exp(-1); 150 + 850 * exp(-0.5); 500; 500 * exp(-0.5)], "AbsTol", 1e-9);
            testCase.verifyEqual(thrust, p.motor_thrust_coeff_n_s2 * omega.^2, "AbsTol", 1e-9);
        end
    end

    methods (Static, Access = private)
        function p = params()
            m = motor_params().motor_params;
            r = rigid_body_params().rigid_body_params;
            p = struct("time_constant_up_s", m.time_constant_up_s, "time_constant_down_s", m.time_constant_down_s, ...
                "SIM_GZ_EC_MAX", m.SIM_GZ_EC_MAX, "motor_thrust_coeff_n_s2", r.motor_thrust_coeff_n_s2);
        end
    end
end
