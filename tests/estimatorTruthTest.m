classdef estimatorTruthTest < matlab.unittest.TestCase
    % estimator.truthToEstimate (ADR-0004, issue #49): the ideal estimator copies the three *_groundtruth topics to
    % the estimate topics and derives vehicle_acceleration = R^T (a - g). With the gyro filter on it applies PX4's
    % filters of sensors/vehicle_angular_velocity (v1.18.0): LowPassFilter2p (second order) at IMU_GYRO_CUTOFF on the
    % rates and AlphaFilter (first order, tau = 1/(2 pi fc)) at IMU_DGYRO_CUTOFF on the angular acceleration.
    % Expected gains are written out below from the filter definitions, not read from the code.

    properties (Constant)
        Dt = 0.002;   % s, estimator rate group (vehicle_angular_velocity, 500 Hz)
    end

    methods (TestClassSetup)
        function addFolders(testCase)
            root = fileparts(fileparts(mfilename("fullpath")));
            for folder = ["src", "tests", "icd", "config/estimator"]
                testCase.applyFixture(matlab.unittest.fixtures.PathFixture(fullfile(root, folder)));
            end
        end
    end

    methods (Test)
        function estimateEqualsTruthWhenFilterOff(testCase)
            p = estimatorTruthTest.params(false);
            gt = estimatorTruthTest.truth(1234567, [1.5; -2.5; -10.25], [0.5; -0.25; 0.125], [0.1; 0.2; -0.3], ...
                [0.9; 0.1; -0.2; 0.3] / norm([0.9; 0.1; -0.2; 0.3]), [0.3; -0.4; 0.5], [0.01; -0.02; 0.03]);

            gt.vehicle_local_position_groundtruth.timestamp_sample = uint64(1234001);
            gt.vehicle_attitude_groundtruth.timestamp = uint64(1234569);
            gt.vehicle_attitude_groundtruth.timestamp_sample = uint64(1234500);
            gt.vehicle_angular_velocity_groundtruth.timestamp = uint64(1234571);
            gt.vehicle_angular_velocity_groundtruth.timestamp_sample = uint64(1234501);
            [est, ~] = estimator.truthToEstimate(gt, estimator.truthToEstimateInit(p), p, testCase.Dt);

            lp = gt.vehicle_local_position_groundtruth;
            e = est.vehicle_local_position;
            testCase.verifyEqual([lp.ax; lp.ay; lp.az], [0.01; -0.02; 0.03], "the helper wired the acceleration");
            for name = ["x", "y", "z", "vx", "vy", "vz", "ax", "ay", "az", "heading"]
                testCase.verifyTrue(isequal(e.(name), lp.(name)), name + " is bit-identical to the truth");
            end
            testCase.verifyTrue(isequal(e.z_deriv, lp.vz), "z_deriv equals vz");
            testCase.verifyTrue(e.xy_valid && e.z_valid && e.v_xy_valid && e.v_z_valid, "valid flags");
            testCase.verifyFalse(e.dist_bottom_valid);
            testCase.verifyEqual(e.dist_bottom, 0);
            testCase.verifyEqual(e.dist_bottom_sensor_bitfield, uint8(0));
            testCase.verifyTrue(isequal(est.vehicle_attitude.q, gt.vehicle_attitude_groundtruth.q), "q bit-identical");
            testCase.verifyTrue(isequal(est.vehicle_angular_velocity.xyz, gt.vehicle_angular_velocity_groundtruth.xyz), "xyz bit-identical");
            testCase.verifyTrue(isequal(est.vehicle_angular_velocity.xyz_derivative, ...
                gt.vehicle_angular_velocity_groundtruth.xyz_derivative), "xyz_derivative bit-identical");
            testCase.verifyEqual(e.timestamp, uint64(1234567));
            testCase.verifyEqual(e.timestamp_sample, uint64(1234001));
            testCase.verifyEqual(est.vehicle_attitude.timestamp, uint64(1234569));
            testCase.verifyEqual(est.vehicle_attitude.timestamp_sample, uint64(1234500));
            testCase.verifyEqual(est.vehicle_angular_velocity.timestamp, uint64(1234571));
            testCase.verifyEqual(est.vehicle_angular_velocity.timestamp_sample, uint64(1234501));
        end

        function outputsMatchTheBusDefinitions(testCase)
            p = estimatorTruthTest.params(true);
            gt = estimatorTruthTest.truth(250, zeros(3, 1), zeros(3, 1), zeros(3, 1), [1; 0; 0; 0], zeros(3, 1), zeros(3, 1));
            [est, ~] = estimator.truthToEstimate(gt, estimator.truthToEstimateInit(p), p, testCase.Dt);

            testCase.verifyEqual(sort(string(fieldnames(est))), sort(["vehicle_local_position"; "vehicle_attitude"; ...
                "vehicle_angular_velocity"; "vehicle_acceleration"]));
            for pair = {"vehicle_local_position", "VehicleLocalPosition"; "vehicle_attitude", "VehicleAttitude"; ...
                    "vehicle_angular_velocity", "VehicleAngularVelocity"; "vehicle_acceleration", "VehicleAcceleration"}'
                expected = px4test.busStruct(pair{2});
                actual = est.(pair{1});
                testCase.verifyEqual(string(fieldnames(actual)), string(fieldnames(expected)), pair{1} + " field names and order");
                for field = string(fieldnames(expected))'
                    testCase.verifyEqual(class(actual.(field)), class(expected.(field)), pair{1} + "." + field + " class");
                    testCase.verifyEqual(size(actual.(field)), size(expected.(field)), pair{1} + "." + field + " size");
                end
            end
        end

        function rateFilterHasUnitDcGain(testCase)
            p = estimatorTruthTest.params(true);
            s = estimator.truthToEstimateInit(p);
            n = round(0.5 / testCase.Dt);
            for k = 1:(10 + n)
                level = double(k > 10) * [1; -2; 0.5];   % 0, then a step to 1, -2, 0.5 on the three axes
                gt = estimatorTruthTest.truth(uint64(k) * 2000, zeros(3, 1), zeros(3, 1), level, ...
                    [1; 0; 0; 0], level, zeros(3, 1));
                gt.vehicle_angular_velocity_groundtruth.xyz_derivative = level;
                [est, s] = estimator.truthToEstimate(gt, s, p, testCase.Dt);
            end
            testCase.verifyEqual(est.vehicle_angular_velocity.xyz, [1; -2; 0.5], "AbsTol", 1e-9);
            testCase.verifyEqual(est.vehicle_angular_velocity.xyz_derivative, [1; -2; 0.5], "AbsTol", 1e-9);
        end

        function rateFilterFollowsTheSecondOrderButterworthShape(testCase)
            % |H(f)| = 1 / sqrt(1 + (tan(pi f / fs) / tan(pi fc / fs))^4), the bilinear Butterworth with prewarp at fc.
            fs = 1 / testCase.Dt; fc = 40;
            for f = [4 10 40 80 120]   % 40 Hz: -3 dB
                expected = 1 / sqrt(1 + (tan(pi * f / fs) / tan(pi * fc / fs))^4);
                testCase.verifyEqual(testCase.measuredGain(f, "xyz"), expected * ones(3, 1), "AbsTol", 2e-3, sprintf("%g Hz", f));
            end
        end

        function accelerationFilterIsFirstOrderAtTheDerivativeCutoff(testCase)
            % AlphaFilter: alpha = dt / (tau + dt), tau = 1 / (2 pi fc); |H(w)| = alpha / |1 - (1 - alpha) e^(-j w dt)|.
            fs = 1 / testCase.Dt; fc = 20;
            alpha = testCase.Dt / (1 / (2 * pi * fc) + testCase.Dt);
            for f = [2 20 60]
                w = 2 * pi * f / fs;
                expected = alpha / abs(1 - (1 - alpha) * exp(-1j * w));
                testCase.verifyEqual(testCase.measuredGain(f, "xyz_derivative"), expected * ones(3, 1), "AbsTol", 2e-3, sprintf("%g Hz", f));
            end
        end

        function filtersStartAtTheFirstSample(testCase)
            % PX4 resets both filters to the first sample, so there is no start-up transient.
            p = estimatorTruthTest.params(true);
            gt = estimatorTruthTest.truth(2000, zeros(3, 1), zeros(3, 1), [3; -2; 1], [1; 0; 0; 0], zeros(3, 1), zeros(3, 1));
            gt.vehicle_angular_velocity_groundtruth.xyz_derivative = [4; 5; -6];

            [est, ~] = estimator.truthToEstimate(gt, estimator.truthToEstimateInit(p), p, testCase.Dt);

            testCase.verifyEqual(est.vehicle_angular_velocity.xyz, [3; -2; 1], "AbsTol", 1e-12);
            testCase.verifyEqual(est.vehicle_angular_velocity.xyz_derivative, [4; 5; -6], "AbsTol", 1e-12);
        end

        function cutoffOutsideTheValidRangeDisablesThatFilter(testCase)
            % PX4 disables a filter whose cutoff is <= 0 or >= fs/2 (LowPassFilter2p::set_cutoff_frequency,
            % AlphaFilter::setCutoffFreq): the output equals the input, sample by sample.
            for invalid = [0, -5, 250, 400]
                p = estimatorTruthTest.params(true);
                p.IMU_GYRO_CUTOFF = invalid;
                p.IMU_DGYRO_CUTOFF = invalid;
                s = estimator.truthToEstimateInit(p);
                for k = 1:5
                    v = [k; -2 * k; 0.5] * 0.1;
                    gt = estimatorTruthTest.truth(uint64(k) * 2000, zeros(3, 1), zeros(3, 1), v, [1; 0; 0; 0], -v, zeros(3, 1));
                    [est, s] = estimator.truthToEstimate(gt, s, p, testCase.Dt);
                    testCase.verifyTrue(isequal(est.vehicle_angular_velocity.xyz, v), "cutoff " + invalid);
                    testCase.verifyTrue(isequal(est.vehicle_angular_velocity.xyz_derivative, -v), "cutoff " + invalid);
                end
            end
        end

        function accelerationAtRestIsMinusG(testCase)
            p = estimatorTruthTest.params(true);
            gt = estimatorTruthTest.truth(250, [0; 0; -10], zeros(3, 1), zeros(3, 1), [1; 0; 0; 0], zeros(3, 1), zeros(3, 1));

            [est, ~] = estimator.truthToEstimate(gt, estimator.truthToEstimateInit(p), p, testCase.Dt);

            testCase.verifyEqual(est.vehicle_acceleration.xyz, [0; 0; -9.80665], "AbsTol", 1e-9);
        end

        function accelerationIsTheSpecificForceInTheBodyFrame(testCase)
            p = estimatorTruthTest.params(true);
            phi = deg2rad(30);   % roll about the body x axis (FRD to NED)
            q = [cos(phi / 2); sin(phi / 2); 0; 0];
            at = estimatorTruthTest.truth(250, zeros(3, 1), zeros(3, 1), zeros(3, 1), q, zeros(3, 1), zeros(3, 1));
            [est, ~] = estimator.truthToEstimate(at, estimator.truthToEstimateInit(p), p, testCase.Dt);
            % hover, rolled by 30 deg: f = R^T (0, 0, -g) = (0, -g sin(phi), -g cos(phi))
            testCase.verifyEqual(est.vehicle_acceleration.xyz, [0; -9.80665 * sin(phi); -9.80665 * cos(phi)], "AbsTol", 1e-9);

            moving = estimatorTruthTest.truth(250, zeros(3, 1), zeros(3, 1), zeros(3, 1), [1; 0; 0; 0], zeros(3, 1), [1; 2; 3]);
            [est, ~] = estimator.truthToEstimate(moving, estimator.truthToEstimateInit(p), p, testCase.Dt);
            testCase.verifyEqual(est.vehicle_acceleration.xyz, [1; 2; 3 - 9.80665], "AbsTol", 1e-12);

            % both at once: f = R^T (a - g) with a = (1, 2, 3), g = (0, 0, 9.80665), R a roll by phi about x:
            % R^T v = (v1, c v2 + s v3, -s v2 + c v3) for v = (1, 2, 3 - 9.80665)
            both = estimatorTruthTest.truth(250, zeros(3, 1), zeros(3, 1), zeros(3, 1), q, zeros(3, 1), [1; 2; 3]);
            [est, ~] = estimator.truthToEstimate(both, estimator.truthToEstimateInit(p), p, testCase.Dt);
            v = [1; 2; 3 - 9.80665];
            expected = [v(1); cos(phi) * v(2) + sin(phi) * v(3); -sin(phi) * v(2) + cos(phi) * v(3)];
            testCase.verifyEqual(est.vehicle_acceleration.xyz, expected, "AbsTol", 1e-12);
        end

        function sameInputsGiveBitIdenticalOutput(testCase)
            % Pure function: all state is in s (no persistent), so a rerun reproduces the run (AGENTS rule 9).
            p = estimatorTruthTest.params(true);
            runs = cell(1, 2);
            for r = 1:2
                s = estimator.truthToEstimateInit(p);
                for k = 1:50
                    gt = estimatorTruthTest.truth(uint64(k) * 2000, zeros(3, 1), zeros(3, 1), sin(k * [0.1; 0.2; 0.3]), ...
                        [1; 0; 0; 0], cos(k * [0.3; 0.2; 0.1]), zeros(3, 1));
                    [est, s] = estimator.truthToEstimate(gt, s, p, testCase.Dt);
                end
                runs{r} = est;
            end
            testCase.verifyTrue(isequal(runs{1}, runs{2}));
        end

        function badInputIsRejected(testCase)
            p = estimatorTruthTest.params(true);
            s = estimator.truthToEstimateInit(p);
            gt = estimatorTruthTest.truth(250, zeros(3, 1), zeros(3, 1), zeros(3, 1), [1; 0; 0; 0], zeros(3, 1), zeros(3, 1));
            testCase.verifyError(@() estimator.truthToEstimate(rmfield(gt, "vehicle_attitude_groundtruth"), s, p, testCase.Dt), "estimator:input");
            testCase.verifyError(@() estimator.truthToEstimate(gt, s, p, 0), "estimator:params");
            testCase.verifyError(@() estimator.truthToEstimate(gt, s, p, NaN), "estimator:params");
            q = p; q.gyro_filter_on = 1;   % must be a logical
            testCase.verifyError(@() estimator.truthToEstimate(gt, s, q, testCase.Dt), "estimator:params");
            for field = ["IMU_GYRO_CUTOFF", "IMU_DGYRO_CUTOFF", "gravity_m_s2"]
                for bad = {NaN, Inf, [40 50], single(40), 40 + 1i}
                    q = p; q.(field) = bad{1};
                    testCase.verifyError(@() estimator.truthToEstimate(gt, s, q, testCase.Dt), "estimator:params", field);
                end
            end
            q = p; q.gravity_m_s2 = 0;   % gravity must be positive
            testCase.verifyError(@() estimator.truthToEstimate(gt, s, q, testCase.Dt), "estimator:params");
        end

        function defaultParametersKeepTheFilterOn(testCase)
            testCase.verifyTrue(estimator_params().estimator_params.gyro_filter_on);
        end
    end

    methods (Access = private)
        function gain = measuredGain(testCase, frequencyHz, field)
            % Amplitude of the filtered sine at frequencyHz over whole periods after the transient (lock-in).
            p = estimatorTruthTest.params(true);
            s = estimator.truthToEstimateInit(p);
            nSettle = 400; nMeasure = 500;   % 0.8 s settling, then 1 s = whole periods for the frequencies used
            amplitude = [1; -2; 0.5];   % distinct per axis: an axis mix-up changes a gain
            y = zeros(3, nMeasure); t = zeros(1, nMeasure);
            gt = estimatorTruthTest.truth(0, zeros(3, 1), zeros(3, 1), zeros(3, 1), [1; 0; 0; 0], zeros(3, 1), zeros(3, 1));
            topics = string(fieldnames(gt))';
            for k = 1:(nSettle + nMeasure)
                time = (k - 1) * testCase.Dt;
                v = sin(2 * pi * frequencyHz * time) * amplitude;
                for topic = topics   % building gt anew takes 26 ms
                    gt.(topic).timestamp = uint64(k) * 2000;
                    gt.(topic).timestamp_sample = uint64(k) * 2000;
                end
                gt.vehicle_angular_velocity_groundtruth.xyz = v;
                gt.vehicle_angular_velocity_groundtruth.xyz_derivative = v;
                [est, s] = estimator.truthToEstimate(gt, s, p, testCase.Dt);
                if k > nSettle
                    y(:, k - nSettle) = est.vehicle_angular_velocity.(field);
                    t(k - nSettle) = time;
                end
            end
            gain = 2 * abs(sum(y .* exp(-1j * 2 * pi * frequencyHz * t), 2)) / nMeasure ./ abs(amplitude);
        end
    end

    methods (Static, Access = private)
        function p = params(filterOn)
            p = struct("gyro_filter_on", filterOn, "IMU_GYRO_CUTOFF", 40, "IMU_DGYRO_CUTOFF", 20, "gravity_m_s2", 9.80665);
        end

        function gt = truth(timestamp, position, velocity, rates, q, rateDerivative, aWorld)
            lp = px4test.busStruct("VehicleLocalPosition");
            lp.timestamp = uint64(timestamp); lp.timestamp_sample = uint64(timestamp);
            lp.x = position(1); lp.y = position(2); lp.z = position(3);
            lp.vx = velocity(1); lp.vy = velocity(2); lp.vz = velocity(3);
            lp.heading = 0.25;
            lp.ax = aWorld(1); lp.ay = aWorld(2); lp.az = aWorld(3);
            att = px4test.busStruct("VehicleAttitude");
            att.timestamp = uint64(timestamp); att.timestamp_sample = uint64(timestamp);
            att.q = q;
            av = px4test.busStruct("VehicleAngularVelocity");
            av.timestamp = uint64(timestamp); av.timestamp_sample = uint64(timestamp);
            av.xyz = rates; av.xyz_derivative = rateDerivative;
            lp.xy_valid = true; lp.z_valid = true; lp.v_xy_valid = true; lp.v_z_valid = true;
            gt = struct("vehicle_local_position_groundtruth", lp, "vehicle_attitude_groundtruth", att, ...
                "vehicle_angular_velocity_groundtruth", av);
        end
    end
end
