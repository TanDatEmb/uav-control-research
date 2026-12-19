classdef ctrlPositionCodegenTest < matlab.unittest.TestCase
    % ctrl.positionControl, positionControlInit, thrustToAttitude, frames.quatFromBodyZYaw and quatToYaw must be
    % code-generable (Owner rule of 2026-12-19) and the mex must match MATLAB at 1e-12 over a 500-step sweep through all
    % takeoff states with NaN setpoints, invalid estimates and the failsafe.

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
        function positionControlAndInitGenerateAndMatchMatlab(testCase)
            gains = px4_default_gains().px4_default_gains;
            gains.MPC_THR_HOVER = 0.59;
            p = gains;
            p.MPC_VEL_LP = 0;
            p.MPC_ACC_DECOUPLE = 1;
            s0 = ctrl.positionControlInit(gains, false);
            t = uint64(0);
            lpos0 = struct("timestamp", t, "timestamp_sample", t, "xy_valid", true, "z_valid", true, "v_xy_valid", true, ...
                "v_z_valid", true, "x", 0, "y", 0, "z", 0, "vx", 0, "vy", 0, "vz", 0, "z_deriv", 0, "ax", 0, "ay", 0, "az", 0, ...
                "heading", 0, "dist_bottom_valid", false, "dist_bottom", 0, "dist_bottom_sensor_bitfield", uint8(0));
            sp0 = struct("timestamp", t, "position", zeros(3, 1), "velocity", zeros(3, 1), "acceleration", zeros(3, 1), ...
                "yaw", 0, "yawspeed", 0);
            codegen("-config:mex", "ctrl.positionControlInit", "-args", {gains, false}, "-o", "initMex");
            codegen("-config:mex", "ctrl.positionControl", "-args", {lpos0, sp0, uint8(1), 0, false, 0, s0, p, 0.02}, "-o", "posMex");
            testCase.addTeardown(@() clear("initMex", "posMex"));
            testCase.verifyEqual(initMex(gains, false), s0);
            testCase.verifyEqual(initMex(gains, true), ctrl.positionControlInit(gains, true));

            sM = s0; sC = s0;
            seen = struct("invalid", false, "maxThrust", false, "minThrust", false);
            for k = 1:500
                [lpos, sp, state, speedUp, ground, hover, pk] = ctrlPositionCodegenTest.sweep(lpos0, sp0, p, k);
                [aM, lM, vM, sM] = ctrl.positionControl(lpos, sp, state, speedUp, ground, hover, sM, pk, 0.02);
                [aC, lC, vC, sC] = posMex(lpos, sp, state, speedUp, ground, hover, sC, pk, 0.02);
                testCase.verifyEqual(aC, aM, "AbsTol", 1e-12, "att_sp, k = " + k);
                testCase.verifyEqual(lC, lM, "AbsTol", 1e-12, "lpos_sp, k = " + k);
                testCase.verifyEqual(vC, vM, "valid, k = " + k);
                testCase.verifyEqual(sC, sM, "AbsTol", 1e-12, "state, k = " + k);
                seen.invalid = seen.invalid || ~vM;
                seen.maxThrust = seen.maxThrust || aM.thrust_body(3) < -0.999;
                seen.minThrust = seen.minThrust || (state == 5 && aM.thrust_body(3) > -p.MPC_THR_MIN - 1e-9);
            end
            testCase.verifyEqual(seen, struct("invalid", true, "maxThrust", true, "minThrust", true), "the sweep reaches the corners");
        end

        function helpersGenerateAndMatchMatlab(testCase)
            codegen("-config:mex", "ctrl.thrustToAttitude", "-args", {[0; 0; -1], 0}, "-o", "thrMex");
            codegen("-config:mex", "frames.quatFromBodyZYaw", "-args", {[0; 0; 1], 0}, "-o", "bzMex");
            codegen("-config:mex", "frames.quatToYaw", "-args", {[1; 0; 0; 0]}, "-o", "yawMex");
            testCase.addTeardown(@() clear("thrMex", "bzMex", "yawMex"));
            vectors = {[0; 0; 1], [0; 0; -1], [1; 0; 0], [0; 1; 5e-7], [0; 0; 0], [1e-4; 0; 0], [0.3; -0.2; 0.8], [0.1; 0.9; -0.4]};
            for v = vectors
                for yaw = [0 0.3 -2.5 3.1]
                    q = frames.quatFromBodyZYaw(v{1}, yaw);
                    testCase.verifyEqual(bzMex(v{1}, yaw), q, "AbsTol", 1e-12);
                    testCase.verifyEqual(yawMex(q), frames.quatToYaw(q), "AbsTol", 1e-12);
                    [qM, tM] = ctrl.thrustToAttitude(v{1}, yaw);
                    [qC, tC] = thrMex(v{1}, yaw);
                    testCase.verifyEqual(qC, qM, "AbsTol", 1e-12);
                    testCase.verifyEqual(tC, tM, "AbsTol", 1e-12);
                end
            end
        end
    end

    methods (Static, Access = private)
        function [lpos, sp, state, speedUp, ground, hover, p] = sweep(lpos, sp, p, k)
            % Deterministic inputs of step k: takeoff states in order, then flight with setpoint and estimate segments.
            t = k * 0.02;
            state = uint8(1 + (k > 30) + (k > 60) + (k > 90) + (k > 160));
            lpos.timestamp = uint64(k * 20000);
            lpos.x = 0.5 * sin(t); lpos.y = 0.3 * cos(1.7 * t); lpos.z = -2 + 0.4 * sin(0.8 * t);
            lpos.vx = 0.5 * cos(t); lpos.vy = -0.5 * sin(1.7 * t); lpos.vz = 0.3 * cos(0.8 * t);
            lpos.z_deriv = 0.9 * lpos.vz;
            lpos.heading = 3 * sin(0.2 * t);
            sp.position = [2 * sin(0.3 * t); 1; -3];
            sp.velocity = [0.2; -0.1; NaN];
            sp.acceleration = [NaN; NaN; NaN];
            sp.yaw = 2 * cos(0.3 * t);
            sp.yawspeed = 0.1;
            speedUp = 3;
            ground = k > 250 && k <= 260;
            hover = 0.59 + 0.05 * sin(0.5 * t);
            if k > 90 && k <= 160           % ramp: velocity and acceleration feed-forward
                sp.position = [0; 0; NaN];
                sp.velocity = [NaN; NaN; -1.5 * sin(3 * t)];
                sp.acceleration = [NaN; NaN; -3];
                speedUp = -2 + 0.05 * (k - 90);
            elseif k > 200 && k <= 230      % large steps: saturation up, then down
                sp.position = [30; -20; -30 + 60 * (k > 215)];
                sp.velocity = NaN(3, 1);
            elseif k > 270 && k <= 290      % horizontal acceleration only, tilt limit
                sp.position = [NaN; NaN; -3];
                sp.velocity = NaN(3, 1);
                sp.acceleration = [30; -5; NaN];
            elseif k > 290 && k <= 300      % unpaired xy: failsafe
                sp.position = NaN(3, 1);
                sp.velocity = NaN(3, 1);
                sp.acceleration = [0.3; NaN; NaN];
                speedUp = NaN;
            elseif k > 300 && k <= 310
                lpos.v_xy_valid = false;
            elseif k > 310 && k <= 320
                lpos.v_z_valid = false;
            elseif k > 320 && k <= 330
                lpos.xy_valid = false;
                lpos.z_valid = false;
            elseif k > 330 && k <= 340
                sp.yaw = NaN;
                sp.yawspeed = NaN;
                hover = NaN;
            elseif k > 340 && k <= 360      % weak climb: velocity only z below the land speed
                sp.position = [NaN; NaN; NaN];
                sp.velocity = [0.5; 0.2; 0.35 * sin(5 * t)];
                if k > 350
                    lpos.z_deriv = NaN;   % no blend
                end
            elseif k > 360 && k <= 370
                sp.acceleration = [NaN; NaN; 20];
                sp.position = [0; 0; NaN];
                sp.velocity = NaN(3, 1);
            end
            p.MPC_ACC_DECOUPLE = double(k <= 400);
        end
    end
end
