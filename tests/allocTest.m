classdef allocTest < matlab.unittest.TestCase
    % Control allocation for the four-rotor x500 (issue #51): alloc.effectivenessMatrix, mixMatrix, allocate and
    % motorOutput against PX4 v1.18.0 (ControlAllocationPseudoInverse, ControlAllocationSequentialDesaturation with
    % MC_AIRMODE 0, FunctionMotors, gz ESC range). Expected numbers come from a Python mirror of the v1.18 source
    % (an independent NumPy transcription of those C++ files, kept outside the repo), from the numbers listed in issue #51
    % and from hand calculation; they are not read from the code under test.
    % Tilted motors (issue #359): roll, pitch, yaw and Fz are met exactly, the side force of the axes is left alone.

    properties (TestParameter)
        tilt = struct("equal3", [3 3 3 3], "mixed3231", [3 2 3 1], "onePair3030", [3 0 3 0], "mixed5241", [5 2 4 1], "oneSpin0033", [0 0 3 3])
        hubs = struct("square", [0.174 0.174], "wide", [0.13 0.22], "sitl", "px4_v1_18_sitl")
    end

    methods (TestClassSetup)
        function addFolders(testCase)
            root = fileparts(fileparts(mfilename("fullpath")));
            for folder = ["src", "tests", "config/vehicle", "config/alloc", "config/profiles"]
                testCase.applyFixture(matlab.unittest.fixtures.PathFixture(fullfile(root, folder)));
            end
        end
    end

    methods (Test)
        function effectivenessColumnsAreHandComputed(testCase)
            % x500_corrected: a = 0.174 m, km = 0.016, CT = 6.5, thrust axis (0, 0, -1).
            % Column i = [CT (r x a) - CT km a; CT a], r x a = (-ry, rx, 0).
            B = alloc.effectivenessMatrix(allocTest.params("x500_corrected"));
            a = 0.174; k = 0.016; c = 6.5;
            expected = [ ...
                -c*a,  c*a,  c*a, -c*a; ...
                 c*a, -c*a,  c*a, -c*a; ...
                 c*k,  c*k, -c*k, -c*k; ...
                 0, 0, 0, 0; 0, 0, 0, 0; -c, -c, -c, -c];
            testCase.verifyEqual(B, expected, "AbsTol", 1e-12);
        end

        function mixMatrixOnTheSitlProfileMatchesPx4(testCase)
            [M, ~] = alloc.mixMatrix(alloc.effectivenessMatrix(allocTest.params("px4_v1_18_sitl")));
            expected = [ ...   % roll, pitch, yaw, thrust x, y, z; rotors 0 FR, 1 RL, 2 FL, 3 RR
                -0.43773,  0.70711,  0.90909, 0, 0, -1; ...
                 0.43773, -0.70711,  1.00000, 0, 0, -1; ...
                 0.43773,  0.70711, -0.90909, 0, 0, -1; ...
                -0.43773, -0.70711, -1.00000, 0, 0, -1];
            testCase.verifyEqual(M, expected, "AbsTol", 1e-4);
        end

        function mixMatrixOnTheCorrectedProfileIsSymmetric(testCase)
            [M, ~] = alloc.mixMatrix(alloc.effectivenessMatrix(allocTest.params("x500_corrected")));
            s = 1 / sqrt(2);
            testCase.verifyEqual(M, [-s s 1 0 0 -1; s -s 1 0 0 -1; s s -1 0 0 -1; -s -s -1 0 0 -1], "AbsTol", 1e-4);
        end

        function mixMatrixHasPx4NormalisationScale(testCase)
            % Corrected profile: roll column (1.0 per unit before scaling): hand check of the three scales.
            B = alloc.effectivenessMatrix(allocTest.params("x500_corrected"));
            [~, scale] = alloc.mixMatrix(B);
            a = 0.174; k = 0.016; c = 6.5;
            % pinv columns for this symmetric layout: roll 1/(4 c a), yaw 1/(4 c k), thrust -1/(4 c)
            rollCol = 1 / (4 * c * a);
            expectedRoll = sqrt(4 * rollCol^2 / (4 / 2));    % n = 4 non-zero entries
            testCase.verifyEqual(scale(1:2), expectedRoll * ones(2, 1), "RelTol", 1e-9);
            testCase.verifyEqual(scale(3), 1 / (4 * c * k), "RelTol", 1e-9);
            testCase.verifyEqual(scale(6), 1 / (4 * c), "RelTol", 1e-9);
            testCase.verifyEqual(scale(4:5), scale(6) * ones(2, 1), "RelTol", 1e-12, "all-zero thrust columns use the z scale");
        end

        function hoverGivesEqualCommands(testCase)
            u = allocTest.solve("px4_v1_18_sitl", [0; 0; 0], [0; 0; -0.7287]);
            testCase.verifyEqual(u, 0.7287 * ones(4, 1), "AbsTol", 1e-4);
        end

        function positiveRollRaisesLeftRotors(testCase)
            u = allocTest.solve("px4_v1_18_sitl", [0.1; 0; 0], [0; 0; -0.5]);
            testCase.verifyEqual(u, [0.45623; 0.54377; 0.54377; 0.45623], "AbsTol", 1e-4);
        end

        function saturationCutsThrustKeepsRoll(testCase)
            u = allocTest.solve("px4_v1_18_sitl", [0.5; 0; 0], [0; 0; -0.9]);
            testCase.verifyEqual(u, [0.56227; 1; 1; 0.56227], "AbsTol", 1e-4);
        end

        function yawIsDesaturatedLast(testCase)
            u = allocTest.solve("px4_v1_18_sitl", [0; 0; 1.0], [0; 0; -0.7287]);
            testCase.verifyEqual(u, [0.9617; 1.0; 0.1957; 0.1574], "AbsTol", 1e-4);
        end

        function zeroThrustNeverRaisedForYaw(testCase)
            u = allocTest.solve("px4_v1_18_sitl", [0; 0; 0.3], [0; 0; -0.05]);
            testCase.verifyEqual(u, [0.09545; 0.1; 0.00455; 0], "AbsTol", 1e-4);
        end

        function statusReportsUnallocatedTorque(testCase)
            p = allocTest.params("px4_v1_18_sitl");
            M = alloc.mixMatrix(alloc.effectivenessMatrix(p));
            [~, ok] = alloc.allocate([0.1; 0; 0], [0; 0; -0.5], M, p);
            testCase.verifyTrue(ok.torque_setpoint_achieved);
            testCase.verifyTrue(ok.thrust_setpoint_achieved);
            testCase.verifyEqual(ok.unallocated_torque, zeros(3, 1), "AbsTol", 1e-9);
            [~, sat] = alloc.allocate([0; 0; 1.0], [0; 0; -0.7287], M, p);   % yaw saturates
            testCase.verifyFalse(sat.torque_setpoint_achieved);
            testCase.verifyGreaterThan(sat.unallocated_torque(3), 0.1, "yaw demand was not delivered, same sign as the request");
            testCase.verifyEqual(sat.unallocated_torque(1:2), zeros(2, 1), "AbsTol", 1e-9);
            [~, part] = alloc.allocate([0; 0; 0.6], [0; 0; -0.7287], M, p);   % 0.18 short: norm^2 0.032 is above 1e-6
            testCase.verifyFalse(part.torque_setpoint_achieved);
            testCase.verifyEqual(part.unallocated_torque(3), 0.1787, "AbsTol", 1e-4);
            testCase.verifyEqual(part.unallocated_thrust, [0; 0; -0.15], "AbsTol", 1e-4, "thrust is cut too: -0.15 not delivered");
            testCase.verifyFalse(part.thrust_setpoint_achieved);
        end

        function rollAndPitchBothSaturateOrderMatters(testCase)
            % Roll is desaturated before pitch. Mutants that swap them, drop the 0.5 second pass or change the 0.2 vector
            % threshold or the sign handling of the lower bound give other commands here (differences above 0.1).
            u = allocTest.solve("px4_v1_18_sitl", [-1; -0.6; 0.7], [0; 0; -0.6]);
            testCase.verifyEqual(u, [0.15147; 0.84853; 0; 1], "AbsTol", 1e-4);
        end

        function secondDesaturationPassIsHalfTheGain(testCase)
            u = allocTest.solve("px4_v1_18_sitl", [0.55; -0.9; -0.25], [0; 0; -0.55]);
            testCase.verifyEqual(u, [0; 1; 0; 1], "AbsTol", 1e-4);
        end

        function mixMatrixHasExactZerosWhereTheMotorsDoNotAct(testCase)
            M = alloc.mixMatrix(alloc.effectivenessMatrix(allocTest.params("px4_v1_18_sitl")));
            testCase.verifyEqual(M(:, 4:5), zeros(4, 2), "no thrust in x and y: exactly 0, not rounding noise");
        end

        function entriesBelowOneThousandthAreZeroed(testCase)
            % Near-plus layout: rotors 0 and 1 sit 0.0002 m off the x axis, rotors 2 and 3 off the y axis. The pseudo-inverse
            % has roll and pitch entries of 3.8e-4 there; PX4 zeroes entries below 1e-3 after normalising (before: 7e-4).
            p = allocTest.params("px4_v1_18_sitl");
            geometry = [0.2 0.0002 0.05; -0.2 -0.0002 0.05; 0.0002 -0.2 -0.05; -0.0002 0.2 -0.05];
            for n = 0:3
                p.("CA_ROTOR" + n + "_PX") = geometry(n + 1, 1);
                p.("CA_ROTOR" + n + "_PY") = geometry(n + 1, 2);
                p.("CA_ROTOR" + n + "_KM") = geometry(n + 1, 3);
            end
            [M, scale] = alloc.mixMatrix(alloc.effectivenessMatrix(p));
            testCase.verifyEqual(M, [0 0.70711 1 0 0 -1; 0 -0.70711 1 0 0 -1; 0.70711 0 -1 0 0 -1; -0.70711 0 -1 0 0 -1], ...
                "AbsTol", 1e-4);
            testCase.verifyEqual(scale(1:2), 0.54393 * ones(2, 1), "AbsTol", 1e-4);
            testCase.verifyEqual([M([1 2], 1); M([3 4], 2)], zeros(4, 1), "the zeroed entries are exactly 0");
        end

        function largerRollEntriesDecideTheSharedRollPitchScale(testCase)
            % Geometry with the rotor x and y arms swapped (x 0.22, y 0.13): the roll column is the larger one, so its
            % scale wins for both columns (PX4 takes max(roll_scale, pitch_scale)).
            p = allocTest.params("px4_v1_18_sitl");
            p.CA_ROTOR0_PX = 0.22; p.CA_ROTOR0_PY = 0.13;
            p.CA_ROTOR1_PX = -0.22; p.CA_ROTOR1_PY = -0.13;
            p.CA_ROTOR2_PX = 0.22; p.CA_ROTOR2_PY = -0.13;
            p.CA_ROTOR3_PX = -0.22; p.CA_ROTOR3_PY = 0.13;
            [M, scale] = alloc.mixMatrix(alloc.effectivenessMatrix(p));
            testCase.verifyEqual(M, [-0.70711 0.41784 1 0 0 -1; 0.70711 -0.41784 1 0 0 -1; ...
                0.70711 0.41784 -1 0 0 -1; -0.70711 -0.41784 -1 0 0 -1], "AbsTol", 1e-4);
            testCase.verifyEqual(scale(1:2), 0.41841 * ones(2, 1), "AbsTol", 1e-4);
            u = alloc.allocate([0.1; 0; 0], [0; 0; -0.5], M, p);
            testCase.verifyEqual(u, [0.42929; 0.57071; 0.57071; 0.42929], "AbsTol", 1e-4);
            u = alloc.allocate([0; 0.1; 0], [0; 0; -0.5], M, p);
            testCase.verifyEqual(u, [0.54178; 0.45822; 0.54178; 0.45822], "AbsTol", 1e-4);
        end

        function thrModelFacInvertsQuadratic(testCase)
            p = allocTest.params("x500_corrected");   % THR_MDL_FAC 0.67
            [motors, outputs] = alloc.motorOutput([0.5; 0.5; 0.5; 0.5], true, p);
            x = 0.65202;
            testCase.verifyEqual(outputs.output(1:4), (150 + x * 850) * ones(4, 1), "AbsTol", 0.01);
            testCase.verifyEqual(outputs.output(1), 704.21, "AbsTol", 0.01);
            testCase.verifyEqual(0.67 * x^2 + 0.33 * x, 0.5, "AbsTol", 1e-4, "x solves f x^2 + (1 - f) x = control");
            testCase.verifyEqual(motors.control(1:4), 0.5 * ones(4, 1));
        end

        function linearThrustModelIsTheIdentity(testCase)
            p = allocTest.params("px4_v1_18_sitl");   % THR_MDL_FAC 0
            [~, outputs] = alloc.motorOutput([0; 0.25; 0.5; 1], true, p);
            testCase.verifyEqual(outputs.output(1:4), [150; 362.5; 575; 1000], "AbsTol", 1e-9);
        end

        function hoverCommandIsHoverSpeedOnBothProfiles(testCase)
            % 769.43 rad/s = sqrt(m g / (4 kF)) = control 0.7287 (f 0) = 0.5963 (f 0.67).
            [~, o1] = alloc.motorOutput(0.7287 * ones(4, 1), true, allocTest.params("px4_v1_18_sitl"));
            [~, o2] = alloc.motorOutput(0.5963 * ones(4, 1), true, allocTest.params("x500_corrected"));
            testCase.verifyEqual(o1.output(1:4), 769.43 * ones(4, 1), "AbsTol", 0.05);
            testCase.verifyEqual(o2.output(1:4), 769.43 * ones(4, 1), "AbsTol", 0.05);
        end

        function disarmedGivesNanMotorsAndZeroOutputs(testCase)
            p = allocTest.params("x500_corrected");
            [motors, outputs] = alloc.motorOutput([0.5; 0.5; 0.5; 0.5], false, p);
            testCase.verifyTrue(all(isnan(motors.control)));
            testCase.verifyEqual(size(motors.control), [12 1]);
            testCase.verifyEqual(outputs.output, zeros(16, 1));
            testCase.verifyEqual(outputs.noutputs, uint32(4));
            testCase.verifyEqual(motors.reversible_flags, uint16(0));
        end

        function armedFillsFourSlotsAndNanBeyond(testCase)
            p = allocTest.params("x500_corrected");
            [motors, outputs] = alloc.motorOutput([0.1; 0.2; 0.3; 0.4], true, p, uint64(5000));
            testCase.verifyEqual(motors.control(1:4), [0.1; 0.2; 0.3; 0.4]);
            testCase.verifyTrue(all(isnan(motors.control(5:12))), "slots beyond CA_ROTOR_COUNT are NaN");
            testCase.verifyEqual(outputs.output(5:16), zeros(12, 1));
            testCase.verifyEqual([motors.timestamp, motors.timestamp_sample, outputs.timestamp], uint64([5000 5000 5000]));
        end

        function nanMotorIsStoppedWhileOthersRun(testCase)
            p = allocTest.params("px4_v1_18_sitl");
            [motors, outputs] = alloc.motorOutput([0.5; NaN; 0.5; 0.5], true, p);
            testCase.verifyTrue(isnan(motors.control(2)));
            testCase.verifyEqual(outputs.output(2), 0);
            testCase.verifyEqual(outputs.output([1 3 4]), 575 * ones(3, 1), "AbsTol", 1e-9);
        end

        function disabledMotorsGetTheDisabledSpeedOnlyInTheFourSlots(testCase)
            p = allocTest.params("x500_corrected");
            p.SIM_GZ_EC_DIS = 25;
            [~, outputs] = alloc.motorOutput([0.5; NaN; 0.5; 0.5], false, p);
            testCase.verifyEqual(outputs.output, [25; 25; 25; 25; zeros(12, 1)]);
            [~, outputs] = alloc.motorOutput([0.5; NaN; 0.5; 0.5], true, p);
            testCase.verifyEqual(outputs.output(2), 25);
            testCase.verifyEqual(outputs.output(5:16), zeros(12, 1));
        end

        function commandsAtOrBelowFltEpsilonPassThrough(testCase)
            % PX4 FunctionMotors applies the THR_MDL_FAC inverse only above FLT_EPSILON (1.19e-7); at or below it the command
            % is left as it is. With THR_MDL_FAC 1 (x = sqrt(control) above the threshold): 1e-9 and 1e-7 pass through,
            % 2e-7 and 1e-6 are inverted. (Issue #76; was `> 0` in #51.)
            p = allocTest.params("x500_corrected");
            p.THR_MDL_FAC = 1;
            e = double(eps("single"));
            [~, outputs] = alloc.motorOutput([1e-9; e; 2e-7; 1e-6], true, p);
            testCase.verifyEqual(outputs.output(1:4), 150 + 850 * [1e-9; e; sqrt(2e-7); 1e-3], "RelTol", 1e-12);
        end

        function normalisedTorqueScaleOnTheSdfPlant(testCase)
            % ICD rev 2 F1: on the SDF plant one normalised unit is 4.207 N m (roll, pitch), 0.547 N m (yaw), and
            % thrust -1 is 34.19 N. Measured through the whole chain (allocate, output stage, kF omega^2, quadXWrench)
            % at the hover linearisation of x500_corrected (small commands).
            p = allocTest.params("x500_corrected");
            r = rigid_body_params().rigid_body_params;
            M = alloc.mixMatrix(alloc.effectivenessMatrix(p));
            hover = [0; 0; -0.5963];
            for axisIdx = 1:3
                d = 1e-3; torque = zeros(3, 1); torque(axisIdx) = d;
                [force, tq] = allocTest.wrench(torque, hover, M, p, r);
                expected = [4.207, 4.207, 0.547];
                testCase.verifyEqual(tq(axisIdx) / d, expected(axisIdx), "AbsTol", 0.01, "axis " + axisIdx);
                testCase.verifyEqual(force(3), -r.mass_kg * r.gravity_m_s2, "AbsTol", 0.05, "hover force");
            end
            [force, ~] = allocTest.wrench(zeros(3, 1), [0; 0; -1], M, p, r);
            testCase.verifyEqual(force(3), -34.19, "AbsTol", 0.01, "full thrust");
        end

        function outputIsBoundedAndMonotoneInTheCommand(testCase)
            p = allocTest.params("x500_corrected");
            c = linspace(0, 1, 21)';
            out = zeros(21, 1);
            for k = 1:21
                [~, o] = alloc.motorOutput(c(k) * ones(4, 1), true, p);
                out(k) = o.output(1);
            end
            testCase.verifyGreaterThan(diff(out), 0);
            testCase.verifyEqual([out(1), out(end)], [150, 1000], "AbsTol", 1e-9);
        end

        function allocationAlwaysStaysInRange(testCase)
            p = allocTest.params("px4_v1_18_sitl");
            M = alloc.mixMatrix(alloc.effectivenessMatrix(p));
            rng(1);   % test-local reproducible sample of setpoints, not a simulation seed
            for k = 1:300
                torque = 1.5 * (2 * rand(3, 1) - 1);
                thrust = [0; 0; -rand];
                u = alloc.allocate(torque, thrust, M, p);
                testCase.verifyGreaterThanOrEqual(min(u), 0);
                testCase.verifyLessThanOrEqual(max(u), 1);
            end
        end

        function uprightAxesGiveTheFormulaWithoutTiltBitForBit(testCase)
            % The formula before #359 (hub height 0, axis [0; 0; -1], all six rows) against the new config and code.
            for profile = ["px4_v1_18_sitl", "x500_corrected"]
                p = allocTest.params(profile);
                expected = zeros(6, 4);
                for n = 0:3
                    hub = [p.("CA_ROTOR" + n + "_PX"); p.("CA_ROTOR" + n + "_PY"); 0];
                    expected(1:3, n + 1) = 6.5 * cross(hub, [0; 0; -1]) - 6.5 * p.("CA_ROTOR" + n + "_KM") * [0; 0; -1];
                    expected(4:6, n + 1) = 6.5 * [0; 0; -1];
                end
                B = alloc.effectivenessMatrix(p);
                testCase.verifyEqual(num2hex(B), num2hex(expected), profile);   % num2hex tells -0 from 0
                [M, scale] = alloc.mixMatrix(B);
                [oldM, oldScale] = alloc.mixMatrix(expected);
                testCase.verifyEqual({M, scale}, {oldM, oldScale}, profile);
                zero = alloc.withRotorAxes(p, allocTest.axes(zeros(1, 4), allocTest.hubPositions(p)));
                testCase.verifyEqual(num2hex(alloc.effectivenessMatrix(zero)), num2hex(expected), "0 deg is the default, every bit");
            end
        end

        function tiltedColumnsAreHandComputed(testCase)
            % Rotor 0 at 0.174 (1, 1), -0.06 m, spin +1, 3 deg: lever r = 0.246073 m, so the yaw moment per thrust is
            % r sin 3 + 0.016 cos 3 = 0.01287848 + 0.01597807 m. Roll: y az - z ay - 0.016 ax, the last two terms from the lean.
            p = alloc.withRotorAxes(allocTest.params("x500_corrected"), allocTest.axes([3 0 0 0], 0.174 * [1 -1 1 -1; 1 -1 -1 1]));
            B = alloc.effectivenessMatrix(p) / 6.5;
            testCase.verifyEqual(B(3, 1), 0.02885655, "AbsTol", 1e-7);
            s = 0.0523359562 / sqrt(2); c = 0.9986295348;   % sin and cos of 3 deg
            roll = -0.174 * c + 0.06 * s + 0.016 * s;
            pitch = 0.174 * c + 0.06 * s - 0.016 * s;
            testCase.verifyEqual(B(:, 1), [roll; pitch; 0.02885655; 0; 0; -c], "AbsTol", 1e-7);
        end

        function lengthOfTheAxisDoesNotMatter(testCase)
            axes = allocTest.axes([3 2 3 1], 0.174 * [1 -1 1 -1; 1 -1 -1 1]);
            p = allocTest.params("x500_corrected");
            B = alloc.effectivenessMatrix(alloc.withRotorAxes(p, axes));
            testCase.verifyEqual(alloc.effectivenessMatrix(alloc.withRotorAxes(p, axes .* [2 0.5 7 0.01])), B, "AbsTol", 1e-14);
        end

        function tiltedMixerIsTheInverseOfTheFourRows(testCase, tilt, hubs)
            p = allocTest.tilted(tilt, hubs);
            B = alloc.effectivenessMatrix(p);
            [M, scale] = alloc.mixMatrix(B);
            rows = [1 2 3 6];
            testCase.verifyEqual(M(:, rows), inv(B(rows, :)) ./ scale(rows)', "AbsTol", 1e-12);
            testCase.verifyEqual(M(:, 4:5), zeros(4, 2));
        end

        function tiltedScalesMatchThePythonPort(testCase)
            % Independent NumPy transcription, times 4 CT: roll and pitch, yaw, thrust; and the roll column of 3/0/3/0 deg.
            expected = [3 0 3 0 8.508125 44.867198 1.000683; 0 0 3 3 8.199328 44.547252 1.000489; 5 0 5 0 8.836914 37.811308 1.001895; ...
                3 2 3 1 8.294247 39.180350 1.000871; 3 3 3 3 8.272722 34.654181 1.001372];
            for k = 1:size(expected, 1)
                [M, scale] = alloc.mixMatrix(alloc.effectivenessMatrix(allocTest.tilted(expected(k, 1:4), [0.174 0.174])));
                testCase.verifyEqual(26 * scale([1 2 3 6])', expected(k, [5 5 6 7]), "AbsTol", 1e-5);
                if k == 1, testCase.verifyEqual(M(:, 1), [-0.485; 0.875; 0.485; -0.875], "AbsTol", 1e-3); end
            end
        end

        function everyMotorKeepsPartInTheDesaturationUpToFiveDegrees(testCase)
            % PX4 skips a motor whose entry is below 0.2. The smallest entry over the corners of [0, 5]^4 deg is 0.39345.
            smallest = Inf;
            for corner = (dec2bin(0:15) - '0')' * 5
                M = alloc.mixMatrix(alloc.effectivenessMatrix(allocTest.tilted(corner', [0.174 0.174])));
                smallest = min(smallest, min(abs(M(:, [1 2 3 6])), [], "all"));
            end
            testCase.verifyEqual(smallest, 0.39345, "AbsTol", 1e-4);
        end

        function tiltedRollKeepsPriorityOverLift(testCase)
            % 5/5/0/0 deg, roll 0.1 at thrust 0.9: a motor is above 1, the lift gives way and all three torques arrive (Python port).
            p = allocTest.tilted([5 5 0 0], [0.174 0.174]);
            M = alloc.mixMatrix(alloc.effectivenessMatrix(p));
            [u, status] = alloc.allocate([0.1; 0; 0], [0; 0; -0.9], M, p);
            testCase.verifyEqual(u, [0.327; 0.468; 1; 0.858], "AbsTol", 1e-3);
            testCase.verifyEqual(status.unallocated_torque, zeros(3, 1), "AbsTol", 1e-12);
            testCase.verifyEqual(status.unallocated_thrust(3), -0.237, "AbsTol", 1e-3);
            testCase.verifyTrue(status.torque_setpoint_achieved);
        end

        function tiltedCommandsBelowTheLimitsAreMet(testCase, tilt, hubs)
            % Oracle: moments and lift of the four thrusts summed rotor by rotor with cross products, not the matrix of the code.
            p = allocTest.tilted(tilt, hubs);
            [M, scale] = alloc.mixMatrix(alloc.effectivenessMatrix(p));
            stream = RandStream("mt19937ar", "Seed", 359);
            met = 0;
            for k = 1:200
                torque = 0.1 * (2 * rand(stream, 3, 1) - 1);
                thrust = [0; 0; -0.45 - 0.1 * rand(stream)];
                [u, status] = alloc.allocate(torque, thrust, M, p);
                if any(u <= 0 | u >= 1), continue, end
                met = met + 1;
                delivered = scale .* allocTest.sumOfRotors(u, p);
                testCase.verifyEqual(delivered([1 2 3 6]), [torque; thrust(3)], "AbsTol", 1e-12);
                testCase.verifyTrue(status.torque_setpoint_achieved && status.thrust_setpoint_achieved);
                testCase.verifyEqual([status.unallocated_torque; status.unallocated_thrust], zeros(6, 1), "AbsTol", 1e-12);
            end
            testCase.verifyGreaterThan(met, 150, "most commands lie below the limits");
        end

        function tiltedReportIsThatOfTheClippedMotors(testCase, tilt, hubs)
            p = allocTest.tilted(tilt, hubs);
            [M, scale] = alloc.mixMatrix(alloc.effectivenessMatrix(p));
            stream = RandStream("mt19937ar", "Seed", 360);
            clipped = 0;
            for k = 1:200
                torque = 1.5 * (2 * rand(stream, 3, 1) - 1);
                thrust = [0; 0; -rand(stream)];
                [u, status] = alloc.allocate(torque, thrust, M, p);
                testCase.verifyTrue(all(u >= 0 & u <= 1));
                delivered = scale .* allocTest.sumOfRotors(u, p);
                missing = [torque; thrust(3)] - delivered([1 2 3 6]);
                testCase.verifyEqual([status.unallocated_torque; status.unallocated_thrust(3)], missing, "AbsTol", 1e-12);
                testCase.verifyEqual(status.unallocated_thrust(1:2), zeros(2, 1), "the side force is no missing thrust");
                testCase.verifyEqual(status.torque_setpoint_achieved, sum(missing(1:3) .^ 2) < 1e-6);
                clipped = clipped + ~status.torque_setpoint_achieved;
            end
            testCase.verifyGreaterThan(clipped, 100, "most commands reach a limit");
        end

        function yawGainSuggestionIsTheInverseLever(testCase)
            % Equal angles on a square: yaw moment per lift (r sin d + c cos d) / cos d over c, so 1 + r tan(d) / c; the scale of
            % the matrix counts per thrust, (r sin d + c cos d) / c. 3 deg, r = 0.246073, c = 0.016: 1.80354.
            p = allocTest.params("x500_corrected");
            [k, effectiveness] = alloc.yawGainForTilt(p);
            testCase.verifyEqual([k, effectiveness], [1 1], "upright: exactly 1");
            [k, effectiveness] = alloc.yawGainForTilt(allocTest.tilted([3 3 3 3], [0.174 0.174]));
            testCase.verifyEqual(effectiveness, 1.80354, "AbsTol", 1e-4);
            testCase.verifyEqual(k, 1 / 1.80354, "AbsTol", 1e-4);
            [~, effectiveness] = alloc.yawGainForTilt(allocTest.tilted([0 0 3 3], [0.174 0.174]));
            testCase.verifyEqual(effectiveness, 62.5 / 44.547252, "AbsTol", 1e-6, "scales of tiltedScalesMatchThePythonPort");
        end

        function badAxesAreRejected(testCase)
            p = allocTest.params("x500_corrected");
            q = p; q.CA_ROTOR2_AZ = 0;
            testCase.verifyError(@() alloc.effectivenessMatrix(q), "alloc:params");
            q.CA_ROTOR2_AZ = NaN;
            testCase.verifyError(@() alloc.effectivenessMatrix(q), "alloc:params");
            testCase.verifyError(@() alloc.effectivenessMatrix(rmfield(p, "CA_ROTOR3_AY")), "alloc:params");
            testCase.verifyError(@() alloc.withRotorAxes(p, zeros(3)), "alloc:params");
            testCase.verifyError(@() alloc.withRotorAxes([], zeros(3, 4)), "alloc:params");
        end

        function badInputIsRejected(testCase)
            p = allocTest.params("x500_corrected");
            M = alloc.mixMatrix(alloc.effectivenessMatrix(p));
            testCase.verifyError(@() alloc.allocate([0; 0], [0; 0; -0.5], M, p), "alloc:input");
            testCase.verifyError(@() alloc.allocate([0; 0; NaN], [0; 0; -0.5], M, p), "alloc:input");
            testCase.verifyError(@() alloc.allocate(single([0; 0; 0]), [0; 0; -0.5], M, p), "alloc:input");
            testCase.verifyError(@() alloc.allocate([0; 0; 0], [0; 0; -0.5], M(:, 1:5), p), "alloc:params");
            testCase.verifyError(@() alloc.motorOutput([0.5; 0.5; 0.5], true, p), "alloc:input");
            testCase.verifyError(@() alloc.motorOutput([1.5; 0.5; 0.5; 0.5], true, p), "alloc:input");
            testCase.verifyError(@() alloc.motorOutput([-0.1; 0.5; 0.5; 0.5], true, p), "alloc:input");
            testCase.verifyError(@() alloc.motorOutput(0.5 * ones(4, 1), 1, p), "alloc:input");
            testCase.verifyError(@() alloc.motorOutput(0.5 * ones(4, 1), true, rmfield(p, "THR_MDL_FAC")), "alloc:params");
            q = p; q.THR_MDL_FAC = 1.5;
            testCase.verifyError(@() alloc.motorOutput(0.5 * ones(4, 1), true, q), "alloc:params");
            q = p; q.SIM_GZ_EC_MAX = q.SIM_GZ_EC_MIN;
            testCase.verifyError(@() alloc.motorOutput(0.5 * ones(4, 1), true, q), "alloc:params");
            q = p; q.SIM_GZ_EC_DIS = -1;
            testCase.verifyError(@() alloc.motorOutput(0.5 * ones(4, 1), true, q), "alloc:params");
            q = p; q.SIM_GZ_EC_MIN = [150 150];
            testCase.verifyError(@() alloc.motorOutput(0.5 * ones(4, 1), true, q), "alloc:params");
            q = p; q.CA_ROTOR0_CT = 0;
            testCase.verifyError(@() alloc.effectivenessMatrix(q), "alloc:params");
            q = p; q = rmfield(q, "CA_ROTOR2_KM");
            testCase.verifyError(@() alloc.effectivenessMatrix(q), "alloc:params");
            q = p; q.CA_ROTOR1_PX = NaN;
            testCase.verifyError(@() alloc.effectivenessMatrix(q), "alloc:params");
            testCase.verifyError(@() alloc.mixMatrix(zeros(6, 4)), "alloc:params");
            testCase.verifyError(@() alloc.mixMatrix(ones(6, 3)), "alloc:params");
        end
    end

    methods (Static)
        function p = tilted(tilt_deg, place)
            % Parameters with tilted axes; place: [x y] of the hubs (hub height 0.06 m) or a profile name.
            if isstring(place)
                p = allocTest.params(place);
            else
                p = allocTest.params("x500_corrected");
                xy = place' .* [1 -1 1 -1; 1 -1 -1 1];
                for n = 0:3
                    p.("CA_ROTOR" + n + "_PX") = xy(1, n + 1);
                    p.("CA_ROTOR" + n + "_PY") = xy(2, n + 1);
                end
            end
            p = alloc.withRotorAxes(p, allocTest.axes(tilt_deg, allocTest.hubPositions(p)));
        end

        function a = axes(tilt_deg, xy)
            % Square to the arm, on the side of the reaction torque: lean direction s (-y, x) / r, written out per rotor.
            spin = [1 1 -1 -1];
            a = zeros(3, 4);
            for i = 1:4
                lean = spin(i) * [-xy(2, i); xy(1, i)] / norm(xy(:, i));
                a(:, i) = [sind(tilt_deg(i)) * lean; -cosd(tilt_deg(i))];
            end
        end

        function xy = hubPositions(p)
            xy = [p.CA_ROTOR0_PX p.CA_ROTOR1_PX p.CA_ROTOR2_PX p.CA_ROTOR3_PX; p.CA_ROTOR0_PY p.CA_ROTOR1_PY p.CA_ROTOR2_PY p.CA_ROTOR3_PY];
        end

        function w = sumOfRotors(u, p)
            % [moments; forces] of the thrusts CT u along the declared axes.
            w = zeros(6, 1);
            for i = 1:4
                name = "CA_ROTOR" + (i - 1);
                force = p.(name + "_CT") * u(i) * [p.(name + "_AX"); p.(name + "_AY"); p.(name + "_AZ")];
                w = w + [cross([p.(name + "_PX"); p.(name + "_PY"); p.(name + "_PZ")], force) - p.(name + "_KM") * force; force];
            end
        end
    end

    methods (Static, Access = private)
        function p = params(profile)
            % Profile (rotor geometry, THR_MDL_FAC) + allocation_params + motor_params (SIM_GZ_EC_*): what the model passes.
            p = feval(profile).(profile);
            for source = {allocation_params().allocation_params, motor_params().motor_params}
                names = fieldnames(source{1});
                for k = 1:numel(names)
                    p.(names{k}) = source{1}.(names{k});
                end
            end
        end

        function u = solve(profile, torque, thrust)
            p = allocTest.params(profile);
            M = alloc.mixMatrix(alloc.effectivenessMatrix(p));
            u = alloc.allocate(torque, thrust, M, p);
        end

        function [force, torque] = wrench(torque_sp, thrust_sp, M, p, r)
            u = alloc.allocate(torque_sp, thrust_sp, M, p);
            [~, outputs] = alloc.motorOutput(u, true, p);
            [force, torque] = plant.quadXWrench(r.motor_thrust_coeff_n_s2 * outputs.output(1:4) .^ 2, r);
        end
    end
end
