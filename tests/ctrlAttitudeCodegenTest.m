classdef ctrlAttitudeCodegenTest < matlab.unittest.TestCase
    % ctrl.attitudeControl, attitudeControlInit and the two new frames helpers must be code-generable (Owner rule of
    % 2026-12-19) and the mex must match MATLAB: 1e-12 absolute (the reference model accumulates over the sweep; a wrong
    % branch changes the result by >= 1e-3). verifyEqual with a tolerance fails on NaN.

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
        function attitudeControlAndInitGenerateAndMatchMatlab(testCase)
            p = px4_default_gains().px4_default_gains;
            p.MC_REF_FF = 0.5;   % feed-forward branch active
            s0 = ctrl.attitudeControlInit(p);
            codegen("-config:mex", "ctrl.attitudeControlInit", "-args", {p}, "-o", "initMex");
            codegen("-config:mex", "ctrl.attitudeControl", "-args", {[1; 0; 0; 0], [1; 0; 0; 0], 0, s0, p, 0.004}, "-o", "attMex");
            testCase.addTeardown(@() clear("initMex", "attMex"));
            testCase.verifyEqual(initMex(p), s0);

            sM = s0; sC = s0;
            tilted = false; clamped = false;
            for k = 1:600
                t = k * 0.004;
                q = rpy(0.5 * sin(1.3 * t), 0.4 * cos(0.9 * t), 3 * sin(0.3 * t));
                qsp = rpy(1.2 * sin(0.7 * t + 1), -0.5 * sin(0.5 * t), 2.5 * cos(0.4 * t));
                if k == 300
                    qsp = zeros(4, 1);   % dropped setpoint
                end
                ys = 0.3 * sin(2 * t);
                if k > 500 && k < 510
                    ys = NaN;
                end
                [rM, sM] = ctrl.attitudeControl(q, qsp, ys, sM, p, 0.004);
                [rC, sC] = attMex(q, qsp, ys, sC, p, 0.004);
                testCase.verifyEqual(rC, rM, "AbsTol", 1e-12);
                testCase.verifyEqual(sC.q_ref, sM.q_ref, "AbsTol", 1e-12);
                testCase.verifyEqual(sC.omega_correction, sM.omega_correction, "AbsTol", 1e-12);
                testCase.verifyEqual(sC.omega_command, sM.omega_command, "AbsTol", 1e-12);
                testCase.verifyEqual(sC.ref_initialized, sM.ref_initialized);
                clamped = clamped || any(abs(rM) >= 3.8397);
                tilted = tilted || any(abs(rM) > 0.5 & abs(rM) < 3);
            end
            testCase.verifyTrue(clamped && tilted, "the sweep reaches the clamps and the linear region");

            % Corner branch of the reduced attitude: setpoint level (reference stays level), vehicle upside down about x, about y
            % and nearly so, so e_z and e_z_d are (nearly) opposite. The geometry is checked, not assumed.
            corner = 0;
            for q = {rpy(pi, 0, 0), rpy(pi - 1e-7, 0, 0.3), rpy(0, pi, 0.2), rpy(0.001, pi, 0)}
                sM = s0; sC = s0;
                for k = 1:5
                    [rM, sM] = ctrl.attitudeControl(q{1}, [1; 0; 0; 0], 0, sM, p, 0.004);
                    [rC, sC] = attMex(q{1}, [1; 0; 0; 0], 0, sC, p, 0.004);
                    testCase.verifyEqual(rC, rM, "AbsTol", 1e-12);
                    testCase.verifyEqual(sC.q_ref, sM.q_ref, "AbsTol", 1e-12);
                end
                eZ = frames.rotateBodyToWorld(q{1}, [0; 0; 1]);
                corner = corner + (dot(eZ, [0; 0; 1]) < -1 + 1e-6);
            end
            testCase.verifyEqual(corner, 4, "all four cases have opposite thrust directions");
        end

        function frameHelpersGenerateAndMatchMatlab(testCase)
            codegen("-config:mex", "frames.quatFromTwoVectors", "-args", {[0; 0; 1], [1; 0; 0]}, "-o", "twoMex");
            codegen("-config:mex", "frames.quatFromRotationVector", "-args", {[0; 0; 0]}, "-o", "rotMex");
            codegen("-config:mex", "frames.quatCanonical", "-args", {[1; 0; 0; 0]}, "-o", "canMex");
            codegen("-config:mex", "frames.quatScaleYaw", "-args", {[1; 0; 0; 0], 0.4}, "-o", "yawMex");
            testCase.addTeardown(@() clear("twoMex", "rotMex", "canMex", "yawMex"));
            f = double(eps("single"));
            for v = {[0.5; 0.1; -0.2; 0.3], [-0.5; 0.1; -0.2; 0.3], [0; 0; 0; -1], [0; -1; 0; 0], [0; 0; 2; -1], [0; 0; 0; 0], ...
                    [-1e-8; 1; 0; 0], [-1e-8; -1; 0; 0], [-f; 1; 0; 0], [-2 * f; 1; 0; 0], [-1e-6; 1; 0; 0], [1e-8; -1; 0; 0], [0; 1e-8; 0; -1]}
                testCase.verifyEqual(canMex(v{1}), frames.quatCanonical(v{1}));
            end
            for v = {[cos(0.5); 0.3; -0.2; sin(0.5)], [1 + 1e-12; 0; 0; -1 - 1e-12], [-0.3; 0; 0; 0.9], [0; 0; 0; 1]}
                for w = [0 0.4 1]
                    testCase.verifyEqual(yawMex(v{1}, w), frames.quatScaleYaw(v{1}, w), "AbsTol", 1e-12);
                end
            end
            pairs = {[0; 0; 1], [1; 0; 0]; [0; 0; 1], [0; 0; -1]; [1; 0; 0], [-1; 0; 0]; [0; 1; 0], [0; -1; 0]; ...
                [0.3; -0.2; 0.9], [-0.5; 0.1; -0.8]; [1; 2; 3], [2; 4; 6]; [0; 0; 2], [0; -1e-9; 3]};
            for k = 1:size(pairs, 1)
                testCase.verifyEqual(twoMex(pairs{k, 1}, pairs{k, 2}), frames.quatFromTwoVectors(pairs{k, 1}, pairs{k, 2}), "AbsTol", 1e-12);
            end
            for v = {[0; 0; 0], [5e-11; 0; 0], [2e-10; 0; 0], [0.3; -0.2; 0.5], [0; -pi; 0], [4; 0; 0]}
                testCase.verifyEqual(rotMex(v{1}), frames.quatFromRotationVector(v{1}), "AbsTol", 1e-12);
            end
        end
    end
end

function q = rpy(roll, pitch, yaw)
    cr = cos(roll / 2); sr = sin(roll / 2); cp = cos(pitch / 2); sp = sin(pitch / 2); cy = cos(yaw / 2); sy = sin(yaw / 2);
    q = [cr * cp * cy + sr * sp * sy; sr * cp * cy - cr * sp * sy; cr * sp * cy + sr * cp * sy; cr * cp * sy - sr * sp * cy];
end
