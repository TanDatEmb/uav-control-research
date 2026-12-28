classdef ctrlHoverThrustCodegenTest < matlab.unittest.TestCase
    % ctrl.hoverThrustEstimator and its Init must be code-generable, and the mex must match MATLAB at 1e-12 over a sweep
    % through ground, climb, a jump of the hover thrust, fast flight, landing and disarming.

    methods (TestClassSetup)
        function addFolders(testCase)
            root = fileparts(fileparts(mfilename("fullpath")));
            for folder = ["src", "tests", "config/ctrl", "config/vehicle", "config/alloc", "config/profiles", "icd"]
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
        function stepsOfTheBlocksGenerateAndMatchMatlab(testCase)
            % The step functions of the blocks hover_thrust_estimator and land_detector, chained, from the first tick on.
            p = px4test.effectiveParams("x500_corrected");
            q = hover_thrust_params().hover_thrust_params;
            s = models.hoverThrustEstimatorStepInit(q, true);
            d = ctrl.landDetectorInit(p, false);
            lpos = px4test.busStruct("VehicleLocalPosition");
            att = px4test.busStruct("VehicleAttitude");
            att.q = [1; 0; 0; 0];
            ang = px4test.busStruct("VehicleAngularVelocity");
            accel = px4test.busStruct("VehicleAcceleration");
            accel.xyz = [0; 0; -9.80665];
            traj = px4test.busStruct("TrajectorySetpoint");
            landed = struct("landed", true);
            armed = struct("armed", true);
            thrust = [0; 0; -p.MPC_THR_HOVER];
            hover = s.hover_thrust_estimate;
            codegen("-config:mex", "models.hoverThrustEstimatorStep", "-args", {lpos, att, thrust, zeros(3, 1), landed, armed, s, p, q, 0.002}, "-o", "hteStepMex");
            codegen("-config:mex", "models.landDetectorStep", "-args", {lpos, ang, accel, thrust, traj, true, hover, d, p}, "-o", "landStepMex");
            testCase.addTeardown(@() clear("hteStepMex", "landStepMex"));
            sC = s;
            dC = d;
            for k = 0:299
                lpos.timestamp = uint64(k * 20000);
                lpos.z = -0.05 * k;
                att.timestamp = lpos.timestamp;
                landed.landed = k < 10;
                [hover, s] = models.hoverThrustEstimatorStep(lpos, att, thrust, zeros(3, 1), landed, armed, s, p, q, 0.002);
                [hoverC, sC] = hteStepMex(lpos, att, thrust, zeros(3, 1), landed, armed, sC, p, q, 0.002);
                [out, d] = models.landDetectorStep(lpos, ang, accel, thrust, traj, true, hover, d, p);
                [outC, dC] = landStepMex(lpos, ang, accel, thrust, traj, true, hoverC, dC, p);
                testCase.assertEqual({hoverC, sC, outC, dC}, {hover, s, out, d}, "AbsTol", 1e-12, "k = " + k);
            end
            testCase.verifyTrue(hover.valid, "the run reaches a valid estimate");
        end

        function bothFunctionsGenerateAndMatchMatlab(testCase)
            p = struct("MPC_THR_HOVER", 0.6);
            q = hover_thrust_params().hover_thrust_params;
            s = ctrl.hoverThrustEstimatorInit(p, q, false);
            lpos = px4test.busStruct("VehicleLocalPosition");
            att = px4test.busStruct("VehicleAttitude");
            thrust = px4test.busStruct("VehicleThrustSetpoint");
            codegen("-config:mex", "ctrl.hoverThrustEstimatorInit", "-args", {p, q, false}, "-o", "hteInitMex");
            codegen("-config:mex", "ctrl.hoverThrustEstimator", "-args", {lpos, att, thrust, zeros(3, 1), false, false, s, p, q}, ...
                "-o", "hteMex");
            testCase.addTeardown(@() clear("hteInitMex", "hteMex"));

            testCase.verifyEqual(hteInitMex(p, q, true), ctrl.hoverThrustEstimatorInit(p, q, true));
            s = ctrl.hoverThrustEstimatorInit(p, q, false);
            sC = s;
            valid = false(1, 1000);
            rejected = false(1, 1000);
            for k = 1:1000
                truth = 0.75;
                if k > 400
                    truth = 0.42;
                end
                T = truth * (1 + 0.1 * sin(k / 20));
                now = uint64(k * 20000);
                lpos.timestamp = now;
                lpos.z = -max(0, k - 50) * 0.05;
                lpos.az = -9.80665 * (T / truth - 1) + 0.6 * sin(2.3 * k);
                lpos.vx = 14 * (k > 700);
                lpos.vz = -0.5;
                tilt = 0.2 * sin(k / 30);
                att.timestamp = now - 2000;
                att.q = [cos(tilt / 2); sin(tilt / 2); 0; 0];
                thrust.timestamp = now - 2000;
                thrust.xyz = [0; 0; -T / cos(tilt) - 0.05];
                unallocated = [0; 0; -0.05];
                landed = k <= 60 || k > 900;
                armed = k > 10 && k <= 950;
                [out, s] = ctrl.hoverThrustEstimator(lpos, att, thrust, unallocated, landed, armed, s, p, q);
                [outC, sC] = hteMex(lpos, att, thrust, unallocated, landed, armed, sC, p, q);
                testCase.verifyEqual(outC, out, "AbsTol", 1e-12, "output, k = " + k);
                testCase.verifyEqual(sC, s, "AbsTol", 1e-12, "state, k = " + k);
                valid(k) = out.valid;
                rejected(k) = out.accel_innov_test_ratio >= 1;
            end
            testCase.verifyTrue(any(valid) && any(rejected), "the sweep reaches valid and a rejected measurement");
        end
    end
end
