classdef propulsionRotorMomentumTest < matlab.unittest.TestCase
    % Rotor dynamics on the body, level momentum (issue #87, docs/PLANT_ARCHITECTURE.md 7.5): propulsion.hubWrench alone
    % against hand values, and in propulsion.rotorArrayStep with the rigid body against conservation of angular momentum.
    % The scalar reference and the L0 level are compared in tests/propulsionStagesTest.m.

    properties (Constant)
        Dt = 0.00025;
    end

    properties (TestParameter)
        motor = {'gzLag', 'dcMotor'};   % with ESC passThrough and governor
        axis = struct("up", [0; 0; -1], "tilted", [0.6; 0; -0.8]);
    end

    methods (TestClassSetup)
        function addFolders(testCase)
            root = fileparts(fileparts(mfilename("fullpath")));
            for folder = ["src", "config/vehicle"]
                testCase.applyFixture(matlab.unittest.fixtures.PathFixture(fullfile(root, folder)));
            end
        end
    end

    methods (Test)
        function handValues(testCase)
            % J_r = 3.2e-5, 700 to 710 rad/s in 0.1 s, roll rate 3 rad/s: J_r domega/dt = 0.0032 N m and
            % J_r omega p = 0.06816 N m. a = [0; 0; -1]: body_rates x a = [0; 3; 0].
            [pr, pp] = propulsionRotorMomentumTest.params("gzLag");
            pp.motor.rotor_inertia_kg_m2 = 3.2e-5;
            moment = propulsionRotorMomentumTest.momentOnly(710 * ones(4, 1), 700 * ones(4, 1), [3; 0; 0], pr, pp, 0.1);
            ccw = [0; -0.06816; 0.0032];
            testCase.verifyEqual(moment, ccw * [1 1 -1 -1], "AbsTol", 1e-15, "rotors 1 and 2 turn CCW, 3 and 4 CW");
            % slowing down turns the first part, not the second
            moment = propulsionRotorMomentumTest.momentOnly(710 * ones(4, 1), 720 * ones(4, 1), [3; 0; 0], pr, pp, 0.1);
            testCase.verifyEqual(moment(:, 1), [0; -0.06816; -0.0032], "AbsTol", 1e-15);
        end

        function equalSpeedsGiveNoNetMoment(testCase)
            [pr, pp] = propulsionRotorMomentumTest.params("gzLag");
            stream = RandStream("mt19937ar", "Seed", 87);
            for k = 1:20
                speed = (100 + 900 * rand(stream)) * ones(4, 1);
                moment = propulsionRotorMomentumTest.momentOnly(speed, speed, 5 * randn(stream, 3, 1), pr, pp, testCase.Dt);
                testCase.verifyLessThanOrEqual(abs(sum(moment, 2)), 1e-12);
                testCase.verifyGreaterThan(max(abs(moment), [], "all"), 1e-4, "each rotor has its own moment");
            end
        end

        function spinUpTurnsTheBodyTheOtherWay(testCase, motor)
            % No propeller forces, one CCW rotor from rest: the rotor momentum is -s J_r omega about +z, so
            % I_zz r - s J_r omega stays 0 over 1 s, and the body yaws to the right (r > 0).
            [x, speed, pr, pp, vehicle] = propulsionRotorMomentumTest.spinUp(motor, [0; 0; -1], zeros(3, 1), testCase.Dt, 1);
            testCase.verifyGreaterThan(speed(1, end), 400);
            testCase.verifyGreaterThan(x(13, end), 0.25);
            total = vehicle.inertia_kg_m2(3, 3) * x(13, :) - pp.motor.rotor_inertia_kg_m2 * [pr.spin_dir] * speed;
            testCase.verifyLessThanOrEqual(max(abs(total)), 1e-9, "at every step");
            testCase.verifyLessThanOrEqual(max(abs(x(11:12, :)), [], "all"), 1e-12);
        end

        function angularMomentumIsConserved(testCase, motor, axis)
            % Turning body, one rotor spinning up, no outside torque: R (I w + s J_r omega a) keeps its value in the
            % world. The moment is held over a step, so the error is of first order. Predicted before the first run with
            % an independent calculation: 1.2e-4 (up) and 1.3e-4 (tilted) relative at 0.25 ms; 1.3 with the wrong
            % gyroscopic sign, 0.7 to 0.9 without one or both parts. The time course of the spin-up changes it little.
            rates = [1; -0.5; 0.3];
            error1 = propulsionRotorMomentumTest.momentumError(motor, axis, rates, testCase.Dt);
            error2 = propulsionRotorMomentumTest.momentumError(motor, axis, rates, 2 * testCase.Dt);
            testCase.verifyLessThan(error1, 2e-4);
            testCase.verifyEqual(error2 / error1, 2, "RelTol", 0.05, "first order");
        end

        function reactionOnlyIgnoresTheNewInputs(testCase)
            [pr, pp] = propulsionRotorMomentumTest.params("gzLag");
            pp.level.rotor_body = propulsion.RotorBodyModel.reactionOnly;
            slots = @(x) [x; NaN(8, 1)];
            zero = [zeros(3, 4), NaN(3, 8)];
            wrench = propulsion.hubWrench(slots(5 * ones(4, 1)), slots(0.08 * ones(4, 1)), zero, zero, zero, NaN(12, 1), NaN(12, 1), ...
                struct("body_rates_frd_rad_s", NaN(3, 1)), pr, pp);
            testCase.verifyEqual(wrench.moment_frd_nm(:, 1:4), [zeros(2, 4); 0.08 * [1 1 -1 -1]]);
        end

        function badInputsError(testCase)
            [pr, pp] = propulsionRotorMomentumTest.params("gzLag");
            speed = 700 * ones(4, 1);
            call = @(now, before, rates, pp, dt) propulsionRotorMomentumTest.momentOnly(now, before, rates, pr, pp, dt);
            testCase.verifyError(@() call([NaN; speed(2:4)], speed, zeros(3, 1), pp, 0.1), "propulsion:input");
            testCase.verifyError(@() call(speed, [NaN; speed(2:4)], zeros(3, 1), pp, 0.1), "propulsion:input");
            testCase.verifyError(@() call(speed, speed, [0; NaN; 0], pp, 0.1), "propulsion:input");
            testCase.verifyError(@() call(speed, speed, zeros(3, 1), pp, 0), "propulsion:input");
            testCase.verifyError(@() call(speed, speed, zeros(3, 1), rmfield(pp, "motor"), 0.1), "propulsion:params");
            bad = pp;
            bad.motor.rotor_inertia_kg_m2 = 0;
            testCase.verifyError(@() call(speed, speed, zeros(3, 1), bad, 0.1), "propulsion:params");
        end
    end

    methods (Static)
        function [pr, pp] = params(motor)
            entries = rotor_params();
            pr = entries.p_rotor;
            pp = entries.p_propulsion;
            pp.level.rotor_body = propulsion.RotorBodyModel.momentum;
            pp.level.motor = propulsion.MotorModel.(motor);
            if motor == "dcMotor"
                pp.level.esc = propulsion.EscModel.governor;
            end
        end

        function moment = momentOnly(speed, before, rates, pr, pp, dt)
            % 3x4 moments of propulsion.hubWrench without thrust, torque and propeller side forces.
            zero = [zeros(4, 1); NaN(8, 1)];
            zero3 = [zeros(3, 4), NaN(3, 8)];
            wrench = propulsion.hubWrench(zero, zero, zero3, zero3, zero3, [speed; NaN(8, 1)], [(speed - before) / dt; NaN(8, 1)], ...
                struct("body_rates_frd_rad_s", rates), pr, pp);
            moment = wrench.moment_frd_nm(:, 1:4);
        end

        function [x, speed, pr, pp, vehicle] = spinUp(motor, axis, rates, dt, duration)
            % Rigid body with four rotors that make no force or drag torque; rotor 1 gets 800 rad/s, the others stay at rest.
            % x and speed (4 rotors) hold one column per step, after the step.
            [pr, pp] = propulsionRotorMomentumTest.params(motor);
            pr(1).axis_frd = axis;
            for i = 1:4
                pr(i).thrust_scale = 0;
                pr(i).torque_scale = 0;
            end
            vehicle = rigid_body_params().rigid_body_params;
            vehicle.gravity_m_s2 = 0;
            x = [zeros(6, 1); 1; 0; 0; 0; rates];
            s = propulsion.rotorArrayStepInit(pr, 0);
            none = struct("force_frd_n", zeros(3, 1), "torque_frd_nm", zeros(3, 1));
            steps = round(duration / dt);
            history = zeros(13, steps);
            speed = zeros(4, steps);
            for k = 1:steps
                air = plant.rotorEnvironment(x, zeros(3, 1), 1.225, 100);
                [wrench, telemetry, s] = propulsion.rotorArrayStep([800; zeros(15, 1)], s, air, struct("bus_voltage_v", 14.8), ...
                    pr, pp, dt);
                [force, torque] = plant.wrenchSum(wrench, pr, none, none);
                x = plant.rk4Step(x, force, torque, dt, vehicle);
                history(:, k) = x;
                speed(:, k) = telemetry.rotor_speed_rad_s(1:4);
            end
            x = history;
        end

        function relative = momentumError(motor, axis, rates, dt)
            [x, speed, pr, pp, vehicle] = propulsionRotorMomentumTest.spinUp(motor, axis, rates, dt, 1);
            x = x(:, end);
            before = vehicle.inertia_kg_m2 * rates;
            after = vehicle.inertia_kg_m2 * x(11:13) + pr(1).spin_dir * pp.motor.rotor_inertia_kg_m2 * speed(1, end) * axis;
            relative = norm(frames.rotateBodyToWorld(x(7:10), after) - before) / norm(before);
        end
    end
end
