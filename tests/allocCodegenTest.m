classdef allocCodegenTest < matlab.unittest.TestCase
    % The alloc functions must be code-generable (the .slx calls them from MATLAB Function blocks; Owner rule of
    % 2026-12-19). The mex runs the same algorithm in C: it agrees with MATLAB to rounding, 1e-12 absolute on values
    % of order 1 (a swapped desaturation step changes the commands by >= 1e-2). verifyEqual with a tolerance fails on
    % NaN where max(abs(..)) would hide it. Error branches are tested in MATLAB only.

    methods (TestClassSetup)
        function addFolders(testCase)
            root = fileparts(fileparts(mfilename("fullpath")));
            for folder = ["src", "tests", "config/vehicle", "config/alloc", "config/profiles"]
                testCase.applyFixture(matlab.unittest.fixtures.PathFixture(fullfile(root, folder)));
            end
            [licensed, why] = coder_license("matlab");
            testCase.assumeTrue(licensed, why);
        end
    end

    methods (TestMethodSetup)
        function useTemporaryFolder(testCase)
            fixture = testCase.applyFixture(matlab.unittest.fixtures.TemporaryFolderFixture);
            testCase.applyFixture(matlab.unittest.fixtures.CurrentFolderFixture(fixture.Folder));
        end
    end

    methods (Test)
        function matrixFunctionsGenerateAndMatchMatlab(testCase)
            for profile = ["px4_v1_18_sitl", "x500_corrected"]
                p = allocCodegenTest.params(profile);
                B = alloc.effectivenessMatrix(p);
                if profile == "px4_v1_18_sitl"
                    codegen("-config:mex", "alloc.effectivenessMatrix", "-args", {p}, "-o", "effMex");
                    codegen("-config:mex", "alloc.mixMatrix", "-args", {B}, "-o", "mixMex");
                    testCase.addTeardown(@() clear("effMex", "mixMex"));
                end
                testCase.verifyEqual(effMex(p), B, "AbsTol", 1e-12);
                [Mc, sc] = mixMex(B);
                [Mm, sm] = alloc.mixMatrix(B);
                testCase.verifyEqual(Mc, Mm, "AbsTol", 1e-12);
                testCase.verifyEqual(sc, sm, "AbsTol", 1e-12);
            end
            for tilt = [3 3; 3 2; 3 3; 3 1]   % tilted motors (#359): 3/3/3/3 and 3/2/3/1 deg
                p = allocTest.tilted(tilt', [0.174 0.174]);
                B = alloc.effectivenessMatrix(p);
                testCase.verifyEqual(effMex(p), B, "AbsTol", 1e-12);
                [Mc, sc] = mixMex(B);
                [Mm, sm] = alloc.mixMatrix(B);
                testCase.verifyEqual(Mc, Mm, "AbsTol", 1e-12);
                testCase.verifyEqual(sc, sm, "AbsTol", 1e-12);
            end
        end

        function allocateGeneratesAndMatchesMatlab(testCase)
            p = allocCodegenTest.params("px4_v1_18_sitl");
            M = alloc.mixMatrix(alloc.effectivenessMatrix(p));
            codegen("-config:mex", "alloc.allocate", "-args", {zeros(3, 1), zeros(3, 1), M, p}, "-o", "allocateMex");
            testCase.addTeardown(@() clear("allocateMex"));
            torque = [0.1 0.5 0 0 0.02 -0.3 0.9; 0 0 0 0 -0.01 0.1 0.7; 0 0 1.0 0.3 0.4 -1.0 0.6];
            thrust = [-0.5 -0.9 -0.7287 -0.05 -0.6 -0.3 -0.95];
            saturated = false(1, size(torque, 2));
            for k = 1:size(torque, 2)
                [uM, sM] = alloc.allocate(torque(:, k), [0; 0; thrust(k)], M, p);
                [uC, sC] = allocateMex(torque(:, k), [0; 0; thrust(k)], M, p);
                testCase.verifyEqual(uC, uM, "AbsTol", 1e-12);
                testCase.verifyEqual(sC.unallocated_torque, sM.unallocated_torque, "AbsTol", 1e-12);
                testCase.verifyEqual(sC.unallocated_thrust, sM.unallocated_thrust, "AbsTol", 1e-12);
                testCase.verifyEqual(sC.torque_setpoint_achieved, sM.torque_setpoint_achieved);
                testCase.verifyEqual(sC.thrust_setpoint_achieved, sM.thrust_setpoint_achieved);
                saturated(k) = any(uM == 0 | uM == 1);
            end
            testCase.verifyGreaterThanOrEqual(nnz(saturated), 3, "the sweep reaches the desaturation branches");
            testCase.verifyLessThan(nnz(saturated), size(torque, 2), "and also the linear region");
            for tilt = [3 3; 3 2; 3 3; 3 1]   % tilted motors (#359)
                p = allocTest.tilted(tilt', [0.174 0.174]);
                M = alloc.mixMatrix(alloc.effectivenessMatrix(p));
                for k = 1:size(torque, 2)
                    [uM, sM] = alloc.allocate(torque(:, k), [0; 0; thrust(k)], M, p);
                    [uC, sC] = allocateMex(torque(:, k), [0; 0; thrust(k)], M, p);
                    testCase.verifyEqual(uC, uM, "AbsTol", 1e-12);
                    allocCodegenTest.verifyBusClose(testCase, sC, sM);
                end
            end
        end

        function allocateAirmodeGeneratesAndMatchesMatlab(testCase)
            p = allocCodegenTest.params("px4_v1_18_sitl");
            M = alloc.mixMatrix(alloc.effectivenessMatrix(p));
            codegen("-config:mex", "alloc.allocateAirmode", "-args", {zeros(3, 1), zeros(3, 1), M, p, alloc.Airmode.disabled}, ...
                "-o", "airmodeMex");
            testCase.addTeardown(@() clear("airmodeMex"));
            torque = [0.1 0.5 0 0 0.02 -0.3 0.9 0.2 0; 0 0 0 0 -0.01 0.1 0.7 -0.1 0; 0 0 1.0 0.3 0.4 -1.0 0.6 0 0.2];
            thrust = [-0.5 -0.9 -0.7287 -0.05 -0.6 -0.3 -0.95 0 0];
            commands = zeros(4, size(torque, 2), 3);
            for mode = [alloc.Airmode.disabled, alloc.Airmode.rollPitch, alloc.Airmode.rollPitchYaw]
                for k = 1:size(torque, 2)
                    [uM, sM] = alloc.allocateAirmode(torque(:, k), [0; 0; thrust(k)], M, p, mode);
                    [uC, sC] = airmodeMex(torque(:, k), [0; 0; thrust(k)], M, p, mode);
                    testCase.verifyEqual(uC, uM, "AbsTol", 1e-12);
                    allocCodegenTest.verifyBusClose(testCase, sC, sM);
                    commands(:, k, int32(mode) + 1) = uM;
                end
            end
            for tilt = [3 3; 3 2; 3 3; 3 1]   % tilted motors (#359)
                p = allocTest.tilted(tilt', [0.174 0.174]);
                M = alloc.mixMatrix(alloc.effectivenessMatrix(p));
                for mode = [alloc.Airmode.disabled, alloc.Airmode.rollPitch, alloc.Airmode.rollPitchYaw]
                    for k = 1:size(torque, 2)
                        [uM, sM] = alloc.allocateAirmode(torque(:, k), [0; 0; thrust(k)], M, p, mode);
                        [uC, sC] = airmodeMex(torque(:, k), [0; 0; thrust(k)], M, p, mode);
                        testCase.verifyEqual(uC, uM, "AbsTol", 1e-12);
                        allocCodegenTest.verifyBusClose(testCase, sC, sM);
                    end
                end
            end
            for pair = [1 1 2; 2 3 3]
                testCase.verifyGreaterThan(max(abs(commands(:, :, pair(1)) - commands(:, :, pair(2))), [], "all"), 0.1, "the sweep separates the airmodes");
            end
        end

        function allocatorStepGeneratesAndMatchesMatlab(testCase)
            % The step function of the block, with p.alloc in the layout of models.loopSetup (level.airmode).
            p = models.firstFlightSetup();
            codegen("-config:mex", "models.controlAllocatorStep", "-args", {zeros(3, 1), zeros(3, 1), p.M, p.alloc}, "-o", "stepMex");
            testCase.addTeardown(@() clear("stepMex"));
            for mode = [alloc.Airmode.disabled, alloc.Airmode.rollPitch, alloc.Airmode.rollPitchYaw]
                p.alloc.level.airmode = mode;
                for torque = [0.2 0 0.1; 0 -0.1 0; 0 0.2 0.05]
                    expected = cell(1, 5);
                    actual = cell(1, 5);
                    [expected{:}] = models.controlAllocatorStep(torque, [0; 0; -0.05], p.M, p.alloc);
                    [actual{:}] = stepMex(torque, [0; 0; -0.05], p.M, p.alloc);
                    testCase.verifyEqual(actual([1 5]), expected([1 5]), "AbsTol", 1e-12);
                    testCase.verifyEqual(actual(2:4), expected(2:4));
                end
            end
        end

        function saturationStateGeneratesAndMatchesMatlab(testCase)
            codegen("-config:mex", "alloc.saturationState", "-args", {zeros(4, 1), uint64(0)}, "-o", "saturationMex");
            testCase.addTeardown(@() clear("saturationMex"));
            for control = [1 0; 0 1e-8; 0.5 1 - 1e-8; 0.999 NaN]
                testCase.verifyEqual(saturationMex(control, uint64(7)), alloc.saturationState(control, uint64(7)));
            end
        end

        function outputStageStepGeneratesAndMatchesMatlab(testCase)
            p = allocCodegenTest.params("x500_corrected");
            codegen("-config:mex", "models.outputStageStep", "-args", {zeros(4, 1), true, p}, "-o", "outputStageMex");
            testCase.addTeardown(@() clear("outputStageMex"));
            for control = [1 0 0.5; 0 0.3 0.5; 0.4 1 0.5; 0.999 0.2 0.5]
                for armed = [true false]
                    [motors, outputs, saturation] = models.outputStageStep(control, armed, p);
                    [mexMotors, mexOutputs, mexSaturation] = outputStageMex(control, armed, p);
                    allocCodegenTest.verifyBusClose(testCase, mexMotors, motors);
                    allocCodegenTest.verifyBusClose(testCase, mexOutputs, outputs);
                    testCase.verifyEqual(mexSaturation, saturation);
                end
            end
        end

        function motorOutputGeneratesAndMatchesMatlab(testCase)
            p = allocCodegenTest.params("x500_corrected");
            codegen("-config:mex", "alloc.motorOutput", "-args", {ones(4, 1), true, p, uint64(0)}, "-o", "motorOutputMex");
            codegen("-config:mex", "alloc.motorOutput", "-args", {ones(4, 1), true, p}, "-o", "motorOutput3Mex");
            testCase.addTeardown(@() clear("motorOutputMex", "motorOutput3Mex"));
            for control = {[0.5; 0.5; 0.5; 0.5], [0; 0.25; NaN; 1], [0.1; 0.9; 0.3; 0.0004], [1e-9; 1e-7; 2e-7; 1e-6]}
                for armed = [true false]
                    [mM, oM] = alloc.motorOutput(control{1}, armed, p, uint64(7));
                    [mC, oC] = motorOutputMex(control{1}, armed, p, uint64(7));
                    allocCodegenTest.verifyBusClose(testCase, mC, mM);
                    allocCodegenTest.verifyBusClose(testCase, oC, oM);
                    [m3, o3] = motorOutput3Mex(control{1}, armed, p);
                    [m0, o0] = alloc.motorOutput(control{1}, armed, p);
                    allocCodegenTest.verifyBusClose(testCase, m3, m0);
                    allocCodegenTest.verifyBusClose(testCase, o3, o0);
                end
            end
            [~, o] = motorOutputMex([0.5; 0.5; 0.5; 0.5], true, p, uint64(0));
            testCase.verifyEqual(o.output(1), 704.21, "AbsTol", 0.01, "the mex gives the issue's hand value");
        end
    end

    methods (Static, Access = private)
        function p = params(profile)
            p = feval(profile).(profile);
            for source = {allocation_params().allocation_params, motor_params().motor_params}
                names = fieldnames(source{1});
                for k = 1:numel(names)
                    p.(names{k}) = source{1}.(names{k});
                end
            end
        end

        function verifyBusClose(testCase, actual, expected)
            testCase.verifyEqual(fieldnames(actual), fieldnames(expected));
            for name = reshape(string(fieldnames(expected)), 1, [])
                a = actual.(name); e = expected.(name);
                testCase.verifyEqual(string(class(a)), string(class(e)), name + " class");
                testCase.verifyEqual(size(a), size(e), name + " size");
                if isfloat(e)
                    testCase.verifyEqual(a, e, "AbsTol", 1e-12, name);   % NaN equals NaN here, a finite value never does
                else
                    testCase.verifyEqual(a, e, name);
                end
            end
        end
    end
end
