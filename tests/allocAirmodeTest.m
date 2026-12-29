classdef allocAirmodeTest < matlab.unittest.TestCase
    % MC_AIRMODE 0, 1, 2 (alloc.allocateAirmode), the saturation state of each motor (alloc.saturationState) and the
    % choice of the airmode in models.loopSetup (issue #318). Oracles: the 65 vectors per airmode of the PX4 v1.18.0 unit
    % test (ControlAllocationSequentialDesaturationTest.cpp, PreviousMixingTests*, BSD-3-Clause; only the numbers, in
    % tests/fixtures/px4_airmode_vectors.csv), alloc.allocate for airmode 0, and hand calculation.

    properties (TestParameter)
        airmode = struct("disabled", alloc.Airmode.disabled, "rollPitch", alloc.Airmode.rollPitch, ...
            "rollPitchYaw", alloc.Airmode.rollPitchYaw)
        hubs = struct("square", [0.174 0.174], "wide", [0.13 0.22])
        tilt = struct("equal3", [3 3 3 3], "mixed3231", [3 2 3 1], "onePair3030", [3 0 3 0], "mixed5241", [5 2 4 1], "oneSpin0033", [0 0 3 3])
    end

    methods (TestClassSetup)
        function addFolders(testCase)
            root = fileparts(fileparts(mfilename("fullpath")));
            for folder = ["src", "tools", "tests", "config", "config/vehicle", "config/alloc", "config/profiles"]
                testCase.applyFixture(matlab.unittest.fixtures.PathFixture(fullfile(root, folder)));
            end
        end
    end

    methods (Test)
        function px4UnitTestVectors(testCase, airmode)
            % Rotors of that test: 1 front right, 2 rear right, 3 rear left, 4 front left; every torque entry is 1/4.
            M = [-1 1 1 0 0 -4; -1 -1 -1 0 0 -4; 1 -1 1 0 0 -4; 1 1 -1 0 0 -4] / 4;
            rows = readmatrix(fullfile(fileparts(mfilename("fullpath")), "fixtures", "px4_airmode_vectors.csv"));
            rows = rows(rows(:, 1) == double(airmode), 2:end);
            testCase.assertSize(rows, [65 8]);
            p = allocAirmodeTest.params("x500_corrected");
            for k = 1:65
                u = alloc.allocateAirmode(rows(k, 1:3)', [0; 0; rows(k, 4)], M, p, airmode);
                testCase.verifyEqual(u', rows(k, 5:8), "AbsTol", 1e-6, "vector " + k);   % PX4 is single precision
            end
        end

        function airmodeZeroIsTheOldAllocatorBitForBit(testCase)
            [torque, thrust] = allocAirmodeTest.sweep();
            for profile = ["px4_v1_18_sitl", "x500_corrected"]
                p = allocAirmodeTest.params(profile);
                M = alloc.mixMatrix(alloc.effectivenessMatrix(p));
                for k = 1:size(torque, 2)
                    [u, status] = alloc.allocateAirmode(torque(:, k), thrust(:, k), M, p, alloc.Airmode.disabled);
                    [uOld, statusOld] = alloc.allocate(torque(:, k), thrust(:, k), M, p);
                    testCase.verifyEqual(u, uOld);
                    testCase.verifyEqual(status, statusOld);
                end
            end
        end

        function airmodesAgreeWithoutSaturation(testCase, airmode)
            p = allocAirmodeTest.params("x500_corrected");
            M = alloc.mixMatrix(alloc.effectivenessMatrix(p));
            u = alloc.allocateAirmode([0.05; -0.04; 0.03], [0; 0; -0.6], M, p, airmode);
            testCase.verifyEqual(u, M * [0.05; -0.04; 0.03; 0; 0; -0.6], "AbsTol", 1e-15);
        end

        function airmodesAgreeWithoutTorque(testCase, airmode)
            % models.loopSetup uses this for the command at t = 0. Thrust from below 0 to above 1.
            p = allocAirmodeTest.params("x500_corrected");
            M = alloc.mixMatrix(alloc.effectivenessMatrix(p));
            for thrust_z = [0.2 0 -0.3 -1 -1.4]
                [u, status] = alloc.allocateAirmode(zeros(3, 1), [0; 0; thrust_z], M, p, airmode);
                [expected, expectedStatus] = alloc.allocate(zeros(3, 1), [0; 0; thrust_z], M, p);
                testCase.verifyEqual(u, expected);
                testCase.verifyEqual(status, expectedStatus);
            end
        end

        function rollAtZeroThrustByHand(testCase)
            % x500_corrected: roll entries 1/sqrt(2), so roll 0.2 asks for -0.14142 on the right and 0.14142 on the left motors.
            % Airmode 0 cuts the roll to nothing; 1 and 2 lift all motors by 0.14142.
            a = 0.2 / sqrt(2);
            [u, status] = allocAirmodeTest.solve([0.2; 0; 0], 0, alloc.Airmode.disabled);
            testCase.verifyEqual(u, zeros(4, 1), "AbsTol", 1e-12);
            testCase.verifyFalse(status.torque_setpoint_achieved);
            testCase.verifyEqual(status.unallocated_torque, [0.2; 0; 0], "AbsTol", 1e-12);
            for mode = [alloc.Airmode.rollPitch, alloc.Airmode.rollPitchYaw]
                [u, status] = allocAirmodeTest.solve([0.2; 0; 0], 0, mode);
                testCase.verifyEqual(u, [0; 2 * a; 2 * a; 0], "AbsTol", 1e-12);
                testCase.verifyTrue(status.torque_setpoint_achieved);
                testCase.verifyFalse(status.thrust_setpoint_achieved);
                testCase.verifyEqual(status.unallocated_thrust, [0; 0; a], "AbsTol", 1e-12, "more thrust than asked");
            end
        end

        function yawAtZeroThrustByHand(testCase)
            % Yaw entries are 1: only airmode 2 lifts the motors for yaw.
            for mode = [alloc.Airmode.disabled, alloc.Airmode.rollPitch]
                [u, status] = allocAirmodeTest.solve([0; 0; 0.2], 0, mode);
                testCase.verifyEqual(u, zeros(4, 1), "AbsTol", 1e-12);
                testCase.verifyEqual(status.unallocated_torque, [0; 0; 0.2], "AbsTol", 1e-12);
            end
            [u, status] = allocAirmodeTest.solve([0; 0; 0.2], 0, alloc.Airmode.rollPitchYaw);
            testCase.verifyEqual(u, [0.4; 0.4; 0; 0], "AbsTol", 1e-12);
            testCase.verifyTrue(status.torque_setpoint_achieved);
            testCase.verifyFalse(status.thrust_setpoint_achieved);
            testCase.verifyEqual(status.unallocated_thrust, [0; 0; 0.2], "AbsTol", 1e-12);
        end

        function airmodeTwoGivesUpYawBeforeRollByHand(testCase)
            % Matrix of the PX4 test, every torque entry 1/4. Roll 1.6 and yaw 1.2 at thrust 0.5 ask for
            % 0.5 -+ 0.4 (roll) +- 0.3 (yaw) = [0.4 -0.2 1.2 0.6]. Thrust cannot help: one motor is 0.2 below, one 0.2 above.
            % Yaw drops to 0.1 per motor and the roll stays; a plain clip would give [0.4 0 1 0.6].
            M = [-1 1 1 0 0 -4; -1 -1 -1 0 0 -4; 1 -1 1 0 0 -4; 1 1 -1 0 0 -4] / 4;
            p = allocAirmodeTest.params("x500_corrected");
            u = alloc.allocateAirmode([1.6; 0; 1.2], [0; 0; -0.5], M, p, alloc.Airmode.rollPitchYaw);
            testCase.verifyEqual(u, [0.2; 0; 1; 0.8], "AbsTol", 1e-12);
        end

        function commandsStayInRange(testCase, airmode)
            p = allocAirmodeTest.params("px4_v1_18_sitl");
            M = alloc.mixMatrix(alloc.effectivenessMatrix(p));
            [torque, thrust] = allocAirmodeTest.sweep();
            for k = 1:size(torque, 2)
                u = alloc.allocateAirmode(torque(:, k), thrust(:, k), M, p, airmode);
                testCase.verifyGreaterThanOrEqual(min(u), 0);
                testCase.verifyLessThanOrEqual(max(u), 1);
            end
        end

        function tiltedMotorsMeetTheCommandAndReportWhatIsMissing(testCase, airmode, tilt, hubs)
            % Issue #359: below the limits exact; above them the report equals the sum over the clipped motors.
            p = allocTest.tilted(tilt, hubs);
            [M, scale] = alloc.mixMatrix(alloc.effectivenessMatrix(p));
            stream = RandStream("mt19937ar", "Seed", 359);
            count = [0 0];   % below, at a limit
            for k = 1:200
                torque = (0.1 + 1.4 * (k > 100)) * (2 * rand(stream, 3, 1) - 1);
                thrust = [0; 0; -0.45 - 0.1 * rand(stream)];
                [u, status] = alloc.allocateAirmode(torque, thrust, M, p, airmode);
                delivered = scale .* allocTest.sumOfRotors(u, p);
                missing = [torque; thrust(3)] - delivered([1 2 3 6]);
                testCase.verifyEqual([status.unallocated_torque; status.unallocated_thrust(3)], missing, "AbsTol", 1e-12);
                testCase.verifyEqual(status.unallocated_thrust(1:2), zeros(2, 1));
                testCase.verifyEqual([status.torque_setpoint_achieved, status.thrust_setpoint_achieved], ...
                    [sum(missing(1:3) .^ 2), missing(4)^2] < 1e-6);
                if all(u > 0 & u < 1)
                    count(1) = count(1) + 1;
                    if k <= 100, testCase.verifyEqual(missing, zeros(4, 1), "AbsTol", 1e-12); end
                else
                    count(2) = count(2) + 1;
                end
            end
            testCase.verifyGreaterThan(min(count), 50);
        end

        function tiltedThrustStepMovesOnlyTheThrust(testCase, tilt)
            % Airmode rollPitch, roll at zero thrust: the motors are lifted along the thrust column, so roll, pitch and yaw
            % arrive in full although the entries of that column differ.
            p = allocTest.tilted(tilt, [0.174 0.174]);
            M = alloc.mixMatrix(alloc.effectivenessMatrix(p));
            [u, status] = alloc.allocateAirmode([0.2; 0; 0], zeros(3, 1), M, p, alloc.Airmode.rollPitch);
            testCase.verifyEqual(min(u), 0, "AbsTol", 1e-12);
            testCase.verifyEqual(status.unallocated_torque, zeros(3, 1), "AbsTol", 1e-12);
            testCase.verifyGreaterThan(status.unallocated_thrust(3), 0.05);
        end

        function saturationStateAtAndNextToTheLimits(testCase)
            e = double(eps("single"));   % PX4 FLT_EPSILON; strict comparisons
            s = alloc.saturationState([1; 0; 0.5; 1 - 2 * e]);
            testCase.verifyEqual(s.actuator_saturation, int8([2; -2; 0; 0; zeros(12, 1)]));
            s = alloc.saturationState([1 - e / 2; e / 2; 1 - e; e]);
            testCase.verifyEqual(s.actuator_saturation(1:4), int8([2; -2; 0; 0]));
            s = alloc.saturationState([NaN; 0.5; 0.5; 0.5]);
            testCase.verifyEqual(s.actuator_saturation, zeros(16, 1, "int8"), "a stopped motor is not saturated, as in PX4");
        end

        function saturationFitsTheBus(testCase)
            s = alloc.saturationState([0; 1; 0.5; 0.5], uint64(4000));
            testCase.verifyEqual(s.timestamp, uint64(4000));
            testCase.verifyEqual(alloc.saturationState(0.5 * ones(4, 1)).timestamp, uint64(0));
            root = fileparts(fileparts(mfilename("fullpath")));
            testCase.applyFixture(matlab.unittest.fixtures.PathFixture(fullfile(root, "icd")));
            elements = icd_buses().ActuatorSaturation.Elements;
            testCase.verifyEqual(string(fieldnames(s))', string({elements.Name}));
            for element = reshape(elements, 1, [])
                value = s.(element.Name);
                testCase.verifyEqual(string(class(value)), string(element.DataType), element.Name);
                testCase.verifyEqual(numel(value), element.Dimensions, element.Name);
            end
        end

        function saturationOfAnAllocatedCommand(testCase)
            % The hand case above: right motors at the minimum. Full thrust plus roll: left motors at the maximum.
            u = allocAirmodeTest.solve([0.2; 0; 0], 0, alloc.Airmode.rollPitch);
            testCase.verifyEqual(alloc.saturationState(u).actuator_saturation(1:4), int8([-2; 0; 0; -2]));
            u = allocAirmodeTest.solve([0.2; 0; 0], -1, alloc.Airmode.rollPitch);
            testCase.verifyEqual(alloc.saturationState(u).actuator_saturation(1:4), int8([0; 2; 2; 0]));
        end

        function outputStageGivesOutputsAndState(testCase)
            % Block output_stage: the motor outputs unchanged; the state is that of the command, armed or not.
            p = allocAirmodeTest.params("x500_corrected");
            control = [0; 1; 0.5; 0.25];
            for armed = [true false]
                [motors, outputs, saturation] = models.outputStageStep(control, armed, p);
                [expectedMotors, expectedOutputs] = alloc.motorOutput(control, armed, p);
                testCase.verifyEqual({motors, outputs}, {expectedMotors, expectedOutputs});
                testCase.verifyEqual(saturation.actuator_saturation, [int8([-2; 2; 0; 0]); zeros(12, 1, "int8")]);
            end
        end

        function badInputIsRejected(testCase)
            p = allocAirmodeTest.params("x500_corrected");
            M = alloc.mixMatrix(alloc.effectivenessMatrix(p));
            t = [0; 0; -0.5];
            mode = alloc.Airmode.rollPitch;
            testCase.verifyError(@() alloc.allocateAirmode([0; 0], t, M, p, mode), "alloc:input");
            testCase.verifyError(@() alloc.allocateAirmode([0; 0; NaN], t, M, p, mode), "alloc:input");
            testCase.verifyError(@() alloc.allocateAirmode(zeros(3, 1), single(t), M, p, mode), "alloc:input");
            testCase.verifyError(@() alloc.allocateAirmode(zeros(3, 1), t, M(:, 1:5), p, mode), "alloc:params");
            for bad = {1, propulsion.EscModel.governor, [mode, mode], alloc.Airmode.empty(0, 1)}
                testCase.verifyError(@() alloc.allocateAirmode(zeros(3, 1), t, M, p, bad{1}), "alloc:params");
            end
            testCase.verifyError(@() alloc.saturationState([0; 0; 0]), "alloc:input");
            testCase.verifyError(@() alloc.saturationState(single([0; 0; 0; 0])), "alloc:input");
            testCase.verifyError(@() alloc.saturationState([Inf; 0; 0; 0]), "alloc:input");
            testCase.verifyError(@() alloc.saturationState(zeros(4, 1), 5), "alloc:input");
        end

        function theDefaultIsAirmodeZero(testCase)
            testCase.verifyEqual(allocation_params().allocation_params.MC_AIRMODE, 0);
            p = models.firstFlightSetup();
            testCase.verifyEqual(p.alloc.level.airmode, alloc.Airmode.disabled);
            testCase.verifyFalse(isfield(p.alloc, "MC_AIRMODE"), "p holds the airmode once");
        end

        function theNumbersAreThoseOfPx4(testCase)
            testCase.verifyEqual(int32([alloc.Airmode.disabled, alloc.Airmode.rollPitch, alloc.Airmode.rollPitchYaw]), int32([0 1 2]));
        end

        function levelReachesTheAllocatorStep(testCase, airmode)
            % The step function of the block, called by the model and by tools/run_loop.m.
            [~, ~, cfg] = models.firstFlightSetup();
            before = models.firstFlightSetup(cfg);
            cfg.levels = struct("airmode", airmode);
            p = models.firstFlightSetup(cfg);
            testCase.verifyEqual(p.alloc.level.airmode, airmode);
            torque = [0.2; 0; 0.1];
            [control, achieved, sat_pos, sat_neg, unallocated] = models.controlAllocatorStep(torque, zeros(3, 1), p.M, p.alloc);
            [expected, status] = alloc.allocateAirmode(torque, zeros(3, 1), p.M, p.alloc, airmode);
            testCase.verifyEqual(control, expected);
            testCase.verifyEqual(achieved, status.torque_setpoint_achieved);
            testCase.verifyEqual(unallocated, status.unallocated_torque);
            % Which integrals the rate controller stops: roll and yaw, only yaw, none.
            stopped = [true false true; false false true; false false false];
            testCase.verifyEqual(sat_pos, stopped(int32(airmode) + 1, :)');
            testCase.verifyEqual(sat_neg, false(3, 1));
            p.alloc.level.airmode = alloc.Airmode.disabled;
            testCase.verifyEqual(p, before, "nothing else in p");
        end

        function configValueReachesTheLevel(testCase)
            % A copy of the repo with another MC_AIRMODE in config/alloc/allocation_params.m.
            root = string(fileparts(fileparts(mfilename("fullpath"))));
            copy = string(testCase.applyFixture(matlab.unittest.fixtures.TemporaryFolderFixture).Folder);
            copyfile(fullfile(root, "config"), fullfile(copy, "config"));
            copyfile(fullfile(root, "src"), fullfile(copy, "src"));
            file = fullfile(copy, "config", "alloc", "allocation_params.m");
            text = string(fileread(file));
            old = "p.MC_AIRMODE = 0;";
            testCase.assertEqual(count(text, old), 1);
            saved = path;
            testCase.addTeardown(@() clear("allocation_params"));
            testCase.addTeardown(@() path(saved));
            entries = string(split(saved, pathsep));
            path(strjoin(entries(~startsWith(entries, fullfile(root, ["config", "src"]))), pathsep));
            addpath(fullfile(copy, "src"), fullfile(copy, "config", "alloc"));
            for value = ["2" "3" "NaN" "[0; 99]" "true" "complex(1, 0)"]
                writelines(replace(text, old, "p.MC_AIRMODE = " + value + ";"), file);
                clear("allocation_params");
                testCase.assertTrue(startsWith(string(which("models.firstFlightSetup")), copy));
                if value == "2"
                    testCase.verifyEqual(models.firstFlightSetup().alloc.level.airmode, alloc.Airmode.rollPitchYaw);
                else
                    testCase.verifyError(@() models.firstFlightSetup(), "loop:config");
                end
            end
        end
    end

    methods (Static)
        function p = params(profile)
            p = feval(profile).(profile);
            for source = {allocation_params().allocation_params, motor_params().motor_params}   % as allocTest.params
                for name = string(fieldnames(source{1}))'
                    p.(name) = source{1}.(name);
                end
            end
        end

        function [u, status] = solve(torque, thrust_z, airmode)
            p = allocAirmodeTest.params("x500_corrected");
            M = alloc.mixMatrix(alloc.effectivenessMatrix(p));
            [u, status] = alloc.allocateAirmode(torque, [0; 0; thrust_z], M, p, airmode);
        end

        function [torque, thrust] = sweep()
            % Fixed setpoints, most of them saturating.
            stream = RandStream("twister", "Seed", 318);
            torque = 1.5 * (2 * rand(stream, 3, 300) - 1);
            thrust = [zeros(2, 300); -1.2 * rand(stream, 1, 300)];
        end
    end
end
