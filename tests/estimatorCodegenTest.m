classdef estimatorCodegenTest < matlab.unittest.TestCase
    % estimator.truthToEstimate, util.timeUsToS and util.timeSToUs must be code-generable (the .slx calls them from
    % MATLAB Function blocks; rule of the Owner, 2026-12-19: each function the model calls gets a MEX test in its own
    % PR). The mex is the same algorithm in C, so it agrees with MATLAB to rounding: 1e-12 absolute on values of
    % order 1 to 10 (a wrong filter coefficient or a swapped axis changes them by >= 1e-3). The time helpers are
    % exact. Error branches are not exercised through the mex (their ids are tested in the MATLAB tests).

    properties (Constant)
        Dt = 0.002;
        Tol = 1e-12;
    end

    methods (TestClassSetup)
        function addFolders(testCase)
            root = fileparts(fileparts(mfilename("fullpath")));
            for folder = ["src", "tests", "icd"]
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
        function truthToEstimateGeneratesAndMatchesMatlab(testCase)
            p = struct("gyro_filter_on", true, "IMU_GYRO_CUTOFF", 40, "IMU_DGYRO_CUTOFF", 20, "gravity_m_s2", 9.80665);
            s0 = estimator.truthToEstimateInit(p);
            gt0 = estimatorCodegenTest.truth(1);

            codegen("-config:mex", "estimator.truthToEstimate", "-args", {gt0, s0, p, testCase.Dt}, "-o", "truthToEstimateMex");
            testCase.addTeardown(@() clear("truthToEstimateMex"));

            sM = s0; sC = s0;
            for k = 1:60   % through the filter transient, rotated attitude, non-zero acceleration
                gt = estimatorCodegenTest.truth(k);
                [expected, sM] = estimator.truthToEstimate(gt, sM, p, testCase.Dt);
                [actual, sC] = truthToEstimateMex(gt, sC, p, testCase.Dt);
                testCase.verifyEqual(string(class(actual.vehicle_local_position.timestamp)), "uint64");
                estimatorCodegenTest.verifyStructsClose(testCase, actual, expected);
                estimatorCodegenTest.verifyStructsClose(testCase, sC, sM);
            end
            testCase.verifyGreaterThan(norm(expected.vehicle_angular_velocity.xyz), 0.1, "the signal is not trivial");
            testCase.verifyGreaterThan(norm(expected.vehicle_angular_velocity.xyz - gt.vehicle_angular_velocity_groundtruth.xyz), ...
                1e-3, "the filter really acts");
        end

        function truthToEstimateGeneratesWithTheFilterOff(testCase)
            p = struct("gyro_filter_on", false, "IMU_GYRO_CUTOFF", 40, "IMU_DGYRO_CUTOFF", 20, "gravity_m_s2", 9.80665);
            s0 = estimator.truthToEstimateInit(p);
            gt = estimatorCodegenTest.truth(7);

            codegen("-config:mex", "estimator.truthToEstimate", "-args", {gt, s0, p, testCase.Dt}, "-o", "truthToEstimateOff");
            testCase.addTeardown(@() clear("truthToEstimateOff"));
            [expected, ~] = estimator.truthToEstimate(gt, s0, p, testCase.Dt);
            [actual, ~] = truthToEstimateOff(gt, s0, p, testCase.Dt);

            testCase.verifyTrue(isequal(actual.vehicle_angular_velocity.xyz, gt.vehicle_angular_velocity_groundtruth.xyz));
            estimatorCodegenTest.verifyStructsClose(testCase, actual, expected);
        end

        function timeHelpersGenerateAndMatchMatlabExactly(testCase)
            us = uint64([0 250 2000 4000 20000 999999750 1000000000 5000000250]);
            s = double(us) / 1e6;

            codegen("-config:mex", "util.timeUsToS", "-args", {us}, "-o", "timeUsToSMex");
            codegen("-config:mex", "util.timeSToUs", "-args", {s}, "-o", "timeSToUsMex");
            testCase.addTeardown(@() clear("timeUsToSMex", "timeSToUsMex"));

            testCase.verifyEqual(timeUsToSMex(us), util.timeUsToS(us), "AbsTol", 0);
            backUs = timeSToUsMex(s);
            testCase.verifyClass(backUs, "uint64");
            testCase.verifyEqual(backUs, us, "the 250 us grid survives us -> s -> us in the mex");
            testCase.verifyEqual(timeSToUsMex(s + 0.6e-6), us + uint64(1), "rounds, not truncates");
        end
    end

    methods (Static, Access = private)
        function gt = truth(k)
            % A moving, rolled and yawed vehicle with a changing rate, in the three *_groundtruth topics.
            lp = px4test.busStruct("VehicleLocalPosition");
            att = px4test.busStruct("VehicleAttitude");
            av = px4test.busStruct("VehicleAngularVelocity");
            ts = uint64(k) * 2000;
            for t = ["timestamp", "timestamp_sample"]
                lp.(t) = ts; att.(t) = ts; av.(t) = ts;
            end
            lp.x = 0.1 * k; lp.y = -0.2 * k; lp.z = -10 + 0.01 * k;
            lp.vx = 1.5; lp.vy = -0.5; lp.vz = 0.25; lp.ax = 0.3 * sin(k); lp.ay = -0.2; lp.az = 0.1 * cos(k);
            lp.heading = 0.3;
            lp.xy_valid = true; lp.z_valid = true; lp.v_xy_valid = true; lp.v_z_valid = true;
            q = [cos(0.3); sin(0.3) * [0.6; -0.64; 0.48]];
            att.q = q / norm(q);
            av.xyz = [sin(0.3 * k); -0.5 * cos(0.2 * k); 0.25 * sin(0.5 * k)] * 2;
            av.xyz_derivative = [0.6 * cos(0.3 * k); 0.2 * sin(0.2 * k); 0.4 * cos(0.5 * k)] * 2;
            gt = struct("vehicle_local_position_groundtruth", lp, "vehicle_attitude_groundtruth", att, ...
                "vehicle_angular_velocity_groundtruth", av);
        end

        function verifyStructsClose(testCase, actual, expected)
            testCase.verifyEqual(fieldnames(actual), fieldnames(expected));
            for name = reshape(string(fieldnames(expected)), 1, [])
                a = actual.(name); e = expected.(name);
                if isstruct(e)
                    estimatorCodegenTest.verifyStructsClose(testCase, a, e);
                else
                    testCase.verifyEqual(class(a), class(e), name + " class");
                    testCase.verifyEqual(size(a), size(e), name + " size");
                    if isfloat(e)
                        testCase.verifyLessThanOrEqual(max(abs(a(:) - e(:))), estimatorCodegenTest.Tol, name);
                    else
                        testCase.verifyEqual(a, e, name);
                    end
                end
            end
        end
    end
end
