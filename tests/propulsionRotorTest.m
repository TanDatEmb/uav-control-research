classdef propulsionRotorTest < matlab.unittest.TestCase
    % Rotor group at L0 (issue #85, ADR-0005 D31 to D38): propulsion.rotorStep, rotorStepInit, rotorArrayStep,
    % rotorArrayStepInit, plant.wrenchSum, plant.rotorEnvironment and config/vehicle/rotor_params.m.
    % Oracle: propulsion.motorStep + plant.quadXWrench (the L0 path before #85) within 1e-12.
    % Hand values: exp(-1) = 0.36787944117; tau_up 12.5 ms, tau_down 25 ms; k_F 8.54858e-6, k_Q = 0.016 k_F.

    properties (Constant)
        Dt = 0.00025;
    end

    methods (TestClassSetup)
        function addFolders(testCase)
            root = fileparts(fileparts(mfilename("fullpath")));
            for folder = ["src", "config/vehicle", "config/px4"]
                testCase.applyFixture(matlab.unittest.fixtures.PathFixture(fullfile(root, folder)));
            end
        end
    end

    methods (Test)
        function rotorL0MatchesMotorStepAndQuadXWrench(testCase)
            % Criterion 1: random held commands from -200 to 1200 rad/s (both clamps), 4000 steps.
            [pr, pp] = propulsionRotorTest.params();
            vehicle = rigid_body_params().rigid_body_params;
            motor = motor_params().motor_params;
            pMotor = struct("time_constant_up_s", motor.time_constant_up_s, "time_constant_down_s", motor.time_constant_down_s, ...
                "SIM_GZ_EC_MAX", motor.SIM_GZ_EC_MAX, "motor_thrust_coeff_n_s2", vehicle.motor_thrust_coeff_n_s2);
            stream = RandStream("mt19937ar", "Seed", 85);
            omega0 = [150; 1000; 500; 769.43];
            sOracle = propulsion.motorStepInit(pMotor, omega0);
            s = propulsion.rotorArrayStepInit(pr, omega0);
            ref = NaN(16, 1);
            ref(1:4) = omega0;
            hitMax = false(4, 1); hitMin = false(4, 1); worst = zeros(3, 1);
            for k = 1:4000
                change = rand(stream, 4, 1) < 0.004;   % hold each command about 62 ms (250 steps, > 2 tau_down)
                % a quarter of the new commands at -200, a quarter at 1200 (both clamps), the rest uniform in between
                pick = rand(stream, nnz(change), 1);
                newRef = -200 + 1400 * rand(stream, nnz(change), 1);
                newRef(pick < 0.25) = -200;
                newRef(pick > 0.75) = 1200;
                ref([change; false(12, 1)]) = newRef;
                [omegaO, thrustO, sOracle] = propulsion.motorStep(ref(1:4), sOracle, pMotor, testCase.Dt);
                [forceO, torqueO] = plant.quadXWrench(thrustO, vehicle);
                [w, tel, s] = propulsion.rotorArrayStep(ref, s, propulsionRotorTest.env(), propulsionRotorTest.power(), ...
                    pr, pp, testCase.Dt);
                [force, torque] = plant.wrenchSum(w, pr, propulsionRotorTest.zeroWrench(), propulsionRotorTest.zeroWrench());
                worst = max(worst, [max(abs(tel.rotor_speed_rad_s(1:4) - omegaO)); max(abs(force - forceO)); ...
                    max(abs(torque - torqueO))]);
                hitMax = hitMax | omegaO == pMotor.SIM_GZ_EC_MAX;
                hitMin = hitMin | omegaO == 0;
            end
            testCase.verifyLessThanOrEqual(worst, 1e-12 * ones(3, 1), "speed, force, torque against the oracle");
            testCase.verifyTrue(all(hitMax) && all(hitMin), "every rotor reached both clamps");
            testCase.verifyEqual([s(1:4).omega_rad_s]', sOracle.omega_rad_s, "AbsTol", 1e-12);
        end

        function hoverWrenchIsTheGzHoverPoint(testCase)
            % Hand case: all four at 769.43 rad/s: T = k_F w^2 = 5.0610 N each, zero roll/pitch/yaw torque (spins cancel).
            [pr, pp] = propulsionRotorTest.params();
            [w, tel] = propulsionRotorTest.oneStep(769.43 * ones(4, 1), pr, pp);
            testCase.verifyEqual(tel.rotor_thrust_n(1:4), 8.54858e-6 * 769.43^2 * ones(4, 1), "AbsTol", 1e-12);
            testCase.verifyEqual(w.force_frd_n(:, 1:4), [zeros(2, 4); -tel.rotor_thrust_n(1:4)'], "AbsTol", 1e-12);
            % yaw reaction: CCW (+1) gives +z, k_Q = 0.016 k_F
            testCase.verifyEqual(w.moment_frd_nm(3, 1:4), 0.016 * 8.54858e-6 * 769.43^2 * [1 1 -1 -1], "AbsTol", 1e-12);
            [force, torque] = plant.wrenchSum(w, pr, propulsionRotorTest.zeroWrench(), propulsionRotorTest.zeroWrench());
            testCase.verifyEqual(force, [0; 0; -4 * 8.54858e-6 * 769.43^2], "AbsTol", 1e-12);
            testCase.verifyEqual(torque, zeros(3, 1), "AbsTol", 1e-12);
        end

        function hubMomentsHaveTheFrdSigns(testCase)
            % Only rotor 1 (front right, x = y = +0.174) at 1000 rad/s: T = 8.54858 N along -z at r = (0.174, 0.174, -0.06):
            % r x F = (-y T, x T, 0): roll -1.48745 N m (left wing down), pitch +1.48745 N m (nose up), yaw +k_Q w^2.
            [pr, pp] = propulsionRotorTest.params();
            [w, ~] = propulsionRotorTest.oneStep([1000; 0; 0; 0], pr, pp);
            [force, torque] = plant.wrenchSum(w, pr, propulsionRotorTest.zeroWrench(), propulsionRotorTest.zeroWrench());
            T = 8.54858e-6 * 1000^2;
            testCase.verifyEqual(force, [0; 0; -T], "AbsTol", 1e-12);
            testCase.verifyEqual(torque, [-0.174 * T; 0.174 * T; 0.016 * T], "AbsTol", 1e-12);
        end

        function motorAxesLeanToTheSideOfTheReactionTorque(testCase)
            % Issue #359. Top of the motor (up = -z) leans: 0 back right, 1 forward left, 2 back left, 3 forward right.
            pr = propulsionRotorTest.params();
            hubs = [pr.position_frd_m];
            spin = [pr.spin_dir];
            axis = propulsion.motorAxes(hubs, spin, 3);
            lean = 0.0523359562 / sqrt(2);   % sin 3 deg, 45 deg arms
            testCase.verifyEqual(axis, [lean * [-1 1 -1 1; 1 -1 -1 1]; -0.9986295348 * ones(1, 4)], "AbsTol", 1e-10);
            testCase.verifyEqual(vecnorm(axis), ones(1, 4), "AbsTol", 1e-15);
            for i = 1:4   % the yaw moment of the lean has the sign of the reaction torque, on any hub
                hub = [hubs(1:2, i) .* [0.7; 1.3]; -0.06];
                a = propulsion.motorAxes(hub, spin(i), 2);
                lever = cross(hub, a);
                testCase.verifyEqual(lever(3), spin(i) * norm(hub(1:2)) * sind(2), "AbsTol", 1e-15);
                testCase.verifyEqual(dot(hub(1:2), a(1:2)), 0, "AbsTol", 1e-15, "square to the arm");
            end
        end

        function motorAxesAtZeroAndWithAnError(testCase)
            pr = propulsionRotorTest.params();
            hubs = [pr.position_frd_m];
            spin = [pr.spin_dir];
            [axis, declared] = propulsion.motorAxes(hubs, spin, 0);
            testCase.verifyEqual(num2hex(axis), num2hex([pr.axis_frd]), "0 deg is the default of config, bit for bit");
            testCase.verifyEqual(num2hex(declared), num2hex([pr.axis_frd]));
            [axis, declared] = propulsion.motorAxes(hubs, spin, [3 2 3 1], [0.5 0 0 -2]);
            testCase.verifyEqual(declared, propulsion.motorAxes(hubs, spin, [3 2 3 1]), "the controller does not know the error");
            testCase.verifyEqual(axis(:, 1:3), propulsion.motorAxes(hubs(:, 1:3), spin(1:3), [3.5 2 3]), "AbsTol", 1e-15);
            opposite = propulsion.motorAxes(hubs(:, 4), spin(4), 1);   % 1 - 2 = -1 deg leans to the other side
            testCase.verifyEqual(axis(:, 4), opposite .* [-1; -1; 1], "AbsTol", 1e-15);
        end

        function badMotorAnglesAreRejected(testCase)
            pr = propulsionRotorTest.params();
            hubs = [pr.position_frd_m];
            spin = [pr.spin_dir];
            for bad = {-0.1, 5.1, NaN, Inf, [1 2 3], [1; 2; 3; 4], [0 0 0 6], single(2), []}
                testCase.verifyError(@() propulsion.motorAxes(hubs, spin, bad{1}), "propulsion:params");
            end
            for bad = {NaN, [1 2], "0", 5.1, [0 0 0 -6]}
                testCase.verifyError(@() propulsion.motorAxes(hubs, spin, 0, bad{1}), "propulsion:params");
            end
            testCase.verifyError(@() propulsion.motorAxes([0; 0; -0.06], 1, 2), "propulsion:params");
            testCase.verifyError(@() propulsion.motorAxes(hubs, [1 1 -1 0], 2), "propulsion:params");
            testCase.verifyError(@() propulsion.motorAxes(hubs, [1i 1 -1 -1], 2), "propulsion:params");
            testCase.verifySize(propulsion.motorAxes(hubs, spin, 5), [3 4]);
        end

        function plantAndAllocatorAgreeOnTiltedMotors(testCase)
            % A command below the limits, as thrusts of the plant (k_F w^2): the wrench at the body origin is the one the
            % allocator promises, B u in units of CT, for equal and unequal angles.
            root = fileparts(fileparts(mfilename("fullpath")));
            for folder = ["config/alloc", "config/profiles"]
                testCase.applyFixture(matlab.unittest.fixtures.PathFixture(fullfile(root, folder)));
            end
            [pr, pp] = propulsionRotorTest.params();
            p = x500_corrected().x500_corrected;
            shared = allocation_params().allocation_params;
            for name = string(fieldnames(shared))'
                p.(name) = shared.(name);
            end
            full = 8;   % N, thrust of a rotor at command 1
            for tilt = [3 3 5 0 3; 3 2 2 0 0; 3 3 4 3 3; 3 1 1 3 0]
                [axis, declared] = propulsion.motorAxes([pr.position_frd_m], [pr.spin_dir], tilt');
                p = alloc.withRotorAxes(p, declared);
                for i = 1:4, pr(i).axis_frd = axis(:, i); end
                [M, scale] = alloc.mixMatrix(alloc.effectivenessMatrix(p));
                command = [0.03; -0.02; 0.05; 0; 0; -0.55];
                u = alloc.allocate(command(1:3), command(4:6), M, p);
                testCase.verifyTrue(all(u > 0 & u < 1));
                w = propulsionRotorTest.oneStep(sqrt(full * u / pp.motor_thrust_coeff_n_s2), pr, pp);
                [force, torque] = plant.wrenchSum(w, pr, propulsionRotorTest.zeroWrench(), propulsionRotorTest.zeroWrench());
                testCase.verifyEqual(force(1:2), axis(1:2, :) * (full * u), "AbsTol", 1e-9, "the side force acts on the plant");
                delivered = scale .* [torque; force] * p.CA_ROTOR0_CT / full;
                testCase.verifyEqual(delivered([1 2 3 6]), command([1 2 3 6]), "AbsTol", 1e-9);
            end
        end

        function thrustScaleActsOnOneRotor(testCase)
            % Criterion 3: thrust_scale 0.8 on rotor 3 scales F_3 and r_3 x F_3 only; Q_3 unchanged.
            [pr, pp] = propulsionRotorTest.params();
            omega = [700; 750; 800; 850];
            [w0, t0] = propulsionRotorTest.oneStep(omega, pr, pp);
            pr(3).thrust_scale = 0.8;
            [w1, t1] = propulsionRotorTest.oneStep(omega, pr, pp);
            testCase.verifyEqual(w1.force_frd_n(:, 3), 0.8 * w0.force_frd_n(:, 3), "AbsTol", 1e-12);
            testCase.verifyEqual(t1.rotor_thrust_n(3), 0.8 * t0.rotor_thrust_n(3), "AbsTol", 1e-12);
            testCase.verifyEqual(w1.force_frd_n(:, [1 2 4]), w0.force_frd_n(:, [1 2 4]), "AbsTol", 0);
            testCase.verifyEqual(w1.moment_frd_nm(:, 1:4), w0.moment_frd_nm(:, 1:4), "AbsTol", 0, "reaction torques unchanged");
            zw = propulsionRotorTest.zeroWrench();
            [f0, m0] = plant.wrenchSum(w0, pr, zw, zw);
            [f1, m1] = plant.wrenchSum(w1, pr, zw, zw);
            dF = w1.force_frd_n(:, 3) - w0.force_frd_n(:, 3);
            testCase.verifyEqual(f1 - f0, dF, "AbsTol", 1e-12);
            testCase.verifyEqual(m1 - m0, cross(pr(3).position_frd_m, dF), "AbsTol", 1e-12);
            testCase.verifyNotEqual(dF, zeros(3, 1));
        end

        function torqueScaleActsOnTheReactionOnly(testCase)
            [pr, pp] = propulsionRotorTest.params();
            omega = [700; 750; 800; 850];
            [w0, t0] = propulsionRotorTest.oneStep(omega, pr, pp);
            pr(2).torque_scale = 0.5;
            [w1, t1] = propulsionRotorTest.oneStep(omega, pr, pp);
            testCase.verifyEqual(w1.moment_frd_nm(:, 2), 0.5 * w0.moment_frd_nm(:, 2), "AbsTol", 1e-12);
            testCase.verifyEqual(w1.moment_frd_nm(:, [1 3 4]), w0.moment_frd_nm(:, [1 3 4]), "AbsTol", 0);
            testCase.verifyEqual(w1.force_frd_n, w0.force_frd_n, "AbsTol", 0);
            testCase.verifyEqual(t1.rotor_thrust_n, t0.rotor_thrust_n, "AbsTol", 0);
        end

        function upAndDownTimeConstantsAndTheirScale(testCase)
            % One 12.5 ms step: rotor 1 up (tau_up: exp(-1)), rotor 2 down (tau_down: exp(-0.5)); rotor 3 up with
            % time_constant_scale 2 (exp(-0.5)), rotor 4 down with time_constant_scale 0.5 (exp(-1)).
            [pr, pp] = propulsionRotorTest.params();
            pr(3).time_constant_scale = 2;
            pr(4).time_constant_scale = 0.5;
            s = propulsion.rotorArrayStepInit(pr, [150; 1000; 150; 1000]);
            [~, tel] = propulsion.rotorArrayStep([1000; 150; 1000; 150; zeros(12, 1)], s, propulsionRotorTest.env(), ...
                propulsionRotorTest.power(), pr, pp, 0.0125);
            testCase.verifyEqual(tel.rotor_speed_rad_s(1:4), ...
                [1000 - 850 * exp(-1); 150 + 850 * exp(-0.5); 1000 - 850 * exp(-0.5); 150 + 850 * exp(-1)], "AbsTol", 1e-9);
        end

        function speedIsClampedAndOmegaMaxScaleActs(testCase)
            % 1 s at 1500 rad/s settles on the clamp; rotor 2 with omega_max_scale 0.8 on 800; -100 rad/s clamps at 0.
            [pr, pp] = propulsionRotorTest.params();
            pr(2).omega_max_scale = 0.8;
            s = propulsion.rotorArrayStepInit(pr, [900; 700; 500; 0]);
            for k = 1:4000
                [~, tel, s] = propulsion.rotorArrayStep([1500; 1500; -100; -100; zeros(12, 1)], s, propulsionRotorTest.env(), ...
                    propulsionRotorTest.power(), pr, pp, testCase.Dt);
            end
            testCase.verifyEqual(tel.rotor_speed_rad_s(1:4), [1000; 800; 0; 0], "AbsTol", 0);
        end

        function unusedSlotsAreNaN(testCase)
            % Criterion 4: slots above CA_ROTOR_COUNT are NaN in every numeric field and false in propeller_model_valid.
            [pr, pp] = propulsionRotorTest.params();
            n = propulsionRotorTest.rotorCount();
            [w, tel] = propulsionRotorTest.oneStep(500 * ones(4, 1), pr, pp);
            testCase.verifyTrue(all(isnan(w.force_frd_n(:, n + 1:12)), "all") && all(isnan(w.moment_frd_nm(:, n + 1:12)), "all"));
            testCase.verifyTrue(all(isfinite(w.force_frd_n(:, 1:n)), "all") && all(isfinite(w.moment_frd_nm(:, 1:n)), "all"));
            for f = ["rotor_speed_rad_s", "rotor_thrust_n", "motor_current_a", "battery_current_a", "esc_duty", "winding_temperature_degc"]
                testCase.verifySize(tel.(f), [12 1], f);
                testCase.verifyTrue(all(isnan(tel.(f)(n + 1:12))), f + " padding is NaN");
                testCase.verifyTrue(all(isfinite(tel.(f)(1:n))), f + " used slots are finite");
            end
            testCase.verifyClass(tel.propeller_model_valid, "logical");
            testCase.verifyEqual(tel.propeller_model_valid, [true(n, 1); false(12 - n, 1)]);
            testCase.verifyEqual([tel.motor_current_a(1:n) tel.battery_current_a(1:n) tel.esc_duty(1:n)], zeros(n, 3), "L0 values");
        end

        function busFieldsMatchTheIcd(testCase)
            % The structs carry exactly the RotorWrench, RotorTelemetry and RotorEnvironment elements, in ICD order.
            [pr, pp] = propulsionRotorTest.params();
            [w, tel] = propulsionRotorTest.oneStep(500 * ones(4, 1), pr, pp);
            env = plant.rotorEnvironment([0; 0; -1; zeros(3, 1); 1; 0; 0; 0; zeros(3, 1)], zeros(3, 1), 1.225, 0);
            root = fileparts(fileparts(mfilename("fullpath")));
            testCase.applyFixture(matlab.unittest.fixtures.PathFixture(fullfile(root, "icd")));
            buses = icd_buses();
            names = @(b) string({buses.(b).Elements.Name})';
            testCase.verifyEqual(string(fieldnames(w)), names("RotorWrench"));
            testCase.verifyEqual(string(fieldnames(tel)), names("RotorTelemetry"));
            testCase.verifyEqual(string(fieldnames(env)), names("RotorEnvironment"));
            testCase.verifySize(w.force_frd_n, [3 12]);
        end

        function stateHasAllPlannedFields(testCase)
            % Criterion 5: superset state (ADR-0005 D34); L0 holds the winding temperature at 25 degC.
            s0 = propulsion.rotorStepInit(321);
            testCase.verifyEqual(string(fieldnames(s0)), ["omega_rad_s"; "motor_current_a"; "esc_integrator"; ...
                "rotor_angle_rad"; "winding_temperature_degc"]);
            testCase.verifyEqual(s0, struct("omega_rad_s", 321, "motor_current_a", 0, "esc_integrator", 0, ...
                "rotor_angle_rad", 0, "winding_temperature_degc", 25));
            [pr, pp] = propulsionRotorTest.params();
            s = propulsion.rotorArrayStepInit(pr, 600);
            for k = 1:400
                [~, tel, s] = propulsion.rotorArrayStep([1000; 0; 600; 300; zeros(12, 1)], s, propulsionRotorTest.env(), ...
                    propulsionRotorTest.power(), pr, pp, testCase.Dt);
            end
            testCase.verifyEqual([s(1:4).winding_temperature_degc], 25 * ones(1, 4), "AbsTol", 0);
            testCase.verifyEqual(tel.winding_temperature_degc(1:4), 25 * ones(4, 1), "AbsTol", 0);
            testCase.verifyEqual([s.motor_current_a s.esc_integrator s.rotor_angle_rad], zeros(1, 36), "L0 leaves them at 0");
            testCase.verifyError(@() propulsion.rotorStepInit(-1), "propulsion:input");
            testCase.verifyError(@() propulsion.rotorStepInit(NaN), "propulsion:input");
        end

        function forceAndReactionFollowTheThrustAxis(testCase)
            % A tilted axis a = (0.6, 0, -0.8): F = T a and M = -s Q a for every rotor (spin +1, +1, -1, -1).
            [pr, pp] = propulsionRotorTest.params();
            a = [0.6; 0; -0.8];
            for i = 1:4
                pr(i).axis_frd = a;
            end
            [w, tel] = propulsionRotorTest.oneStep([600; 700; 800; 900], pr, pp);
            T = 8.54858e-6 * [600 700 800 900].^2;
            testCase.verifyEqual(tel.rotor_thrust_n(1:4)', T, "AbsTol", 1e-12);
            testCase.verifyEqual(w.force_frd_n(:, 1:4), a * T, "AbsTol", 1e-12);
            testCase.verifyEqual(w.moment_frd_nm(:, 1:4), -a * (0.016 * T .* [1 1 -1 -1]), "AbsTol", 1e-12);
        end

        function rotorArrayStepInitFillsTheFirstNSlots(testCase)
            % Criterion 10: 1x12, slots 1..N at omega0 (scalar or Nx1), the rest at rest.
            [pr, ~] = propulsionRotorTest.params();
            s = propulsion.rotorArrayStepInit(pr, 769.43);
            testCase.verifySize(s, [1 12]);
            testCase.verifyEqual([s.omega_rad_s], [769.43 * ones(1, 4), zeros(1, 8)]);
            s = propulsion.rotorArrayStepInit(pr, [1; 2; 3; 4]);
            testCase.verifyEqual([s.omega_rad_s], [1 2 3 4, zeros(1, 8)]);
            testCase.verifyEqual(s(12), propulsion.rotorStepInit(0));
            testCase.verifyEqual(s(2), propulsion.rotorStepInit(2));
            testCase.verifyError(@() propulsion.rotorArrayStepInit(pr, [1; 2; 3]), "propulsion:input");
            testCase.verifyError(@() propulsion.rotorArrayStepInit(repmat(pr(1), 1, 13), 0), "propulsion:input");
        end

        function wrenchSumIgnoresTheSlotsAfterN(testCase)
            % Criterion 11: a NaN-padded wrench gives a finite sum equal to the sum of the first N columns; the aero
            % and external inputs add at the origin.
            [pr, ~] = propulsionRotorTest.params();
            stream = RandStream("mt19937ar", "Seed", 11);
            w = struct("force_frd_n", NaN(3, 12), "moment_frd_nm", NaN(3, 12));
            w.force_frd_n(:, 1:4) = randn(stream, 3, 4);
            w.moment_frd_nm(:, 1:4) = randn(stream, 3, 4);
            zw = propulsionRotorTest.zeroWrench();
            [f, m] = plant.wrenchSum(w, pr, zw, zw);
            fRef = sum(w.force_frd_n(:, 1:4), 2);
            mRef = zeros(3, 1);
            for i = 1:4
                mRef = mRef + cross(pr(i).position_frd_m, w.force_frd_n(:, i)) + w.moment_frd_nm(:, i);
            end
            testCase.verifyEqual(f, fRef, "AbsTol", 1e-12);
            testCase.verifyEqual(m, mRef, "AbsTol", 1e-12);
            aero = struct("force_frd_n", [1; 2; 3], "torque_frd_nm", [4; 5; 6]);
            ext = struct("force_frd_n", [-0.5; 0.25; 7], "torque_frd_nm", [0.1; -0.2; 0.3]);
            [f2, m2] = plant.wrenchSum(w, pr, aero, ext);
            testCase.verifyEqual(f2, fRef + [0.5; 2.25; 10], "AbsTol", 1e-12);
            testCase.verifyEqual(m2, mRef + [4.1; 4.8; 6.3], "AbsTol", 1e-12);
        end

        function rotorEnvironmentL0(testCase)
            % Criterion 6: yaw 90 deg (FRD x = NED east), velocity NED (1, 2, -3), zero wind: FRD velocity (2, -1, -3);
            % with wind (0.5, 0.5, 0): (1.5, -0.5, -3). Rates copied, height = ground_z - z = 0.5 - (-10) = 10.5 m,
            % down axis = (0, 0, 1).
            qYaw90 = [cos(pi / 4); 0; 0; sin(pi / 4)];
            x = [3; 4; -10; 1; 2; -3; qYaw90; 0.1; -0.2; 0.3];
            env = plant.rotorEnvironment(x, zeros(3, 1), 1.225, 0.5);
            testCase.verifyEqual(env.air_density_kg_m3, 1.225);
            testCase.verifyEqual(env.air_velocity_frd_m_s, [2; -1; -3], "AbsTol", 1e-12);
            testCase.verifyEqual(env.body_rates_frd_rad_s, [0.1; -0.2; 0.3]);
            testCase.verifyEqual(env.height_agl_m, 10.5, "AbsTol", 1e-12);
            testCase.verifyEqual(env.down_axis_frd, [0; 0; 1], "AbsTol", 1e-12);
            env = plant.rotorEnvironment(x, [0.5; 0.5; 0], 1.0, 0.5);
            testCase.verifyEqual(env.air_velocity_frd_m_s, [1.5; -0.5; -3], "AbsTol", 1e-12);
            testCase.verifyEqual(env.air_density_kg_m3, 1.0);
            % Roll +90 deg (right wing down): FRD y points down, so NED down = FRD +y; NED velocity down 2 m/s = FRD (0, 2, 0).
            qRoll90 = [cos(pi / 4); sin(pi / 4); 0; 0];
            env = plant.rotorEnvironment([0; 0; 0; 0; 0; 2; qRoll90; 0; 0; 0], zeros(3, 1), 1.225, 0);
            testCase.verifyEqual(env.down_axis_frd, [0; 1; 0], "AbsTol", 1e-12);
            testCase.verifyEqual(env.air_velocity_frd_m_s, [0; 2; 0], "AbsTol", 1e-12);
            testCase.verifyEqual(env.height_agl_m, 0);
        end

        function rotorParamsComeFromRigidBodyParams(testCase)
            % Criterion 12: numel(p_rotor) = CA_ROTOR_COUNT; positions and spin equal rigid_body_params; L0 knobs.
            [pr, pp] = propulsionRotorTest.params();
            rb = rigid_body_params().rigid_body_params;
            motor = motor_params().motor_params;
            testCase.verifyNumElements(pr, propulsionRotorTest.rotorCount());
            testCase.verifyEqual([pr.position_frd_m], rb.motor_pos_frd_m);
            testCase.verifyEqual([pr.spin_dir], rb.motor_spin_dir);
            testCase.verifyEqual([pr.axis_frd], repmat([0; 0; -1], 1, 4));
            testCase.verifyEqual([pr.thrust_scale pr.torque_scale pr.time_constant_scale pr.omega_max_scale], ones(1, 16));
            testCase.verifyEqual(pp.level, struct("propeller", propulsion.PropellerModel.gzHover, ...
                "motor", propulsion.MotorModel.gzLag, "esc", propulsion.EscModel.passThrough, ...
                "rotor_body", propulsion.RotorBodyModel.reactionOnly));
            testCase.verifyEqual([pp.ground_effect pp.vortex_ring pp.imbalance pp.winding_inductance pp.winding_temperature], ...
                false(1, 5));
            testCase.verifyEqual([pp.time_constant_up_s pp.time_constant_down_s pp.SIM_GZ_EC_MAX], ...
                [motor.time_constant_up_s motor.time_constant_down_s motor.SIM_GZ_EC_MAX]);
            testCase.verifyEqual(pp.motor_thrust_coeff_n_s2, 8.54858e-6);
            testCase.verifyEqual(pp.rotor_moment_coeff_nm_s2, 1.36777e-7, "AbsTol", 1e-12, "PLANT_ARCHITECTURE k_Q");
        end

        function badInputsAreRejected(testCase)
            [pr, pp] = propulsionRotorTest.params();
            s = propulsion.rotorArrayStepInit(pr, 0);
            e = propulsionRotorTest.env();
            pw = propulsionRotorTest.power();
            testCase.verifyError(@() propulsion.rotorArrayStep(zeros(4, 1), s, e, pw, pr, pp, 0.00025), "propulsion:input");
            testCase.verifyError(@() propulsion.rotorArrayStep([NaN; zeros(15, 1)], s, e, pw, pr, pp, 0.00025), "propulsion:input");
            testCase.verifyError(@() propulsion.rotorArrayStep(zeros(16, 1), s(1:4), e, pw, pr, pp, 0.00025), "propulsion:input");
            testCase.verifyError(@() propulsion.rotorArrayStep(zeros(16, 1), s, e, pw, pr, pp, 0), "propulsion:input");
            testCase.verifyError(@() propulsion.rotorArrayStep(zeros(16, 1), s, e, pw, pr, rmfield(pp, "level"), 0.00025), ...
                "propulsion:params");
            bad = pp; bad.level.propeller = 1;   % not a PropellerModel member
            testCase.verifyError(@() propulsion.rotorArrayStep(zeros(16, 1), s, e, pw, pr, bad, 0.00025), "propulsion:params");
            for f = ["winding_inductance", "winding_temperature"]
                bad = pp; bad.(f) = true;   % not implemented yet
                testCase.verifyError(@() propulsion.rotorArrayStep(zeros(16, 1), s, e, pw, pr, bad, 0.00025), "propulsion:params", f);
            end
            for f = ["time_constant_up_s", "time_constant_down_s", "SIM_GZ_EC_MAX", "motor_thrust_coeff_n_s2", "rotor_moment_coeff_nm_s2"]
                bad = pp; bad.(f) = 0;
                testCase.verifyError(@() propulsion.rotorArrayStep(zeros(16, 1), s, e, pw, pr, bad, 0.00025), "propulsion:params", f);
            end
            for f = ["time_constant_scale", "thrust_scale", "torque_scale", "omega_max_scale"]
                bad = pr; bad(2).(f) = -1;
                testCase.verifyError(@() propulsion.rotorArrayStep(zeros(16, 1), s, e, pw, bad, pp, 0.00025), "propulsion:params", f);
            end
            bad = pr; bad(1).time_constant_scale = 0;
            testCase.verifyError(@() propulsion.rotorArrayStep(zeros(16, 1), s, e, pw, bad, pp, 0.00025), "propulsion:params");
            bad = pr; bad(4).spin_dir = 0;
            testCase.verifyError(@() propulsion.rotorArrayStep(zeros(16, 1), s, e, pw, bad, pp, 0.00025), "propulsion:params");
            sBad = s; sBad(3).omega_rad_s = NaN;
            testCase.verifyError(@() propulsion.rotorArrayStep(zeros(16, 1), sBad, e, pw, pr, pp, 0.00025), "propulsion:input");
            % zero scales are allowed (a failed rotor)
            ok = pr; ok(1).thrust_scale = 0; ok(1).torque_scale = 0; ok(1).omega_max_scale = 0;
            [w0, t0] = propulsion.rotorArrayStep(500 * ones(16, 1), propulsion.rotorArrayStepInit(ok, 500), e, pw, ok, pp, 0.00025);
            testCase.verifyEqual([t0.rotor_speed_rad_s(1) t0.rotor_thrust_n(1) w0.moment_frd_nm(3, 1)], [0 0 0]);
            % plant helpers
            zw = propulsionRotorTest.zeroWrench();
            testCase.verifyError(@() plant.wrenchSum(struct("force_frd_n", zeros(3, 4), "moment_frd_nm", zeros(3, 4)), pr, zw, zw), "plant:size");
            testCase.verifyError(@() plant.rotorEnvironment(zeros(14, 1), zeros(3, 1), 1.225, 0), "plant:size");
            testCase.verifyError(@() plant.rotorEnvironment([zeros(6, 1); 1; 0; 0; 0; NaN; 0; 0], zeros(3, 1), 1.225, 0), "plant:size");
            x0 = [zeros(6, 1); 1; 0; 0; 0; zeros(3, 1)];
            testCase.verifyError(@() plant.rotorEnvironment(x0, zeros(3, 1), 0, 0), "plant:params");
            testCase.verifyError(@() plant.rotorEnvironment(x0, zeros(3, 1), 1.225, NaN), "plant:params");
            % NaN in the unused command slots is allowed (only the first N are read)
            [~, tel] = propulsion.rotorArrayStep([zeros(4, 1); NaN(12, 1)], s, e, pw, pr, pp, 0.00025);
            testCase.verifyEqual(tel.rotor_speed_rad_s(1:4), zeros(4, 1));
        end
    end

    methods (Static)
        function [pr, pp] = params()
            entries = rotor_params();
            pr = entries.p_rotor;
            pp = entries.p_propulsion;
        end

        function n = rotorCount()
            m = px4_param_manifest();
            n = m.value_used(m.name == "CA_ROTOR_COUNT");
        end

        function e = env()
            e = plant.rotorEnvironment([0; 0; -1; zeros(3, 1); 1; 0; 0; 0; zeros(3, 1)], zeros(3, 1), 1.225, 0);
        end

        function p = power()
            p = struct("bus_voltage_v", 14.8);
        end

        function w = zeroWrench()
            w = struct("force_frd_n", zeros(3, 1), "torque_frd_nm", zeros(3, 1));
        end

        function [w, tel] = oneStep(omega, pr, pp)
            % One step with the command equal to the state: the lag leaves the speed unchanged.
            s = propulsion.rotorArrayStepInit(pr, omega);
            [w, tel] = propulsion.rotorArrayStep([omega; zeros(12, 1)], s, propulsionRotorTest.env(), ...
                propulsionRotorTest.power(), pr, pp, propulsionRotorTest.Dt);
        end
    end
end
