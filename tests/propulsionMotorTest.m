classdef propulsionMotorTest < matlab.unittest.TestCase
    % propulsion.motorStep (issue #50): first-order rotor speed lag with separate up and down time constants,
    % clamp to [0, SIM_GZ_EC_MAX], thrust = kF * speed^2 (gz-sim MulticopterMotorModel, velocity type).
    % Hand values: exp(-1) = 0.36787944117, exp(-0.5) = 0.60653065971, tau_up 12.5 ms, tau_down 25 ms.
    % Spin-up from 150 to 1000 rad/s after one tau_up: 1000 - 850 exp(-1) = 687.30; spin-down after one tau_down:
    % 150 + 850 exp(-1) = 462.70 (issue #50, tolerance 0.01 rad/s).

    properties (Constant)
        Dt = 0.00025;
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
        function spinUpReachesTauUpPoint(testCase)
            omega = testCase.settle(150, 1000, 0.0125);
            testCase.verifyEqual(omega, 1000 - 850 * exp(-1) * ones(4, 1), "AbsTol", 1e-9);
            testCase.verifyEqual(omega, 687.30 * ones(4, 1), "AbsTol", 0.01);
        end

        function spinDownUsesTauDown(testCase)
            omega = testCase.settle(1000, 150, 0.025);
            testCase.verifyEqual(omega, 150 + 850 * exp(-1) * ones(4, 1), "AbsTol", 1e-9);
            testCase.verifyEqual(omega, 462.70 * ones(4, 1), "AbsTol", 0.01);
        end

        function upAndDownAreChosenPerRotor(testCase)
            % One 12.5 ms step: rotor 1 up (tau_up: exp(-1)), rotor 2 down (tau_down: exp(-0.5)), rotor 3 at its
            % reference, rotor 4 to the disarmed 0.
            p = propulsionMotorTest.params();
            s = propulsion.motorStepInit(p, [150; 1000; 500; 500]);
            [omega, thrust, ~] = propulsion.motorStep([1000; 150; 500; 0], s, p, 0.0125);
            testCase.verifyEqual(omega, [1000 - 850 * exp(-1); 150 + 850 * exp(-0.5); 500; 500 * exp(-0.5)], "AbsTol", 1e-9);
            testCase.verifyEqual(thrust, p.motor_thrust_coeff_n_s2 * omega.^2, "AbsTol", 1e-12);
        end

        function idleThrustWhenArmedAtZero(testCase)
            p = propulsionMotorTest.params();
            s = propulsion.motorStepInit(p, 150 * ones(4, 1));
            [omega, thrust, ~] = propulsion.motorStep(150 * ones(4, 1), s, p, testCase.Dt);
            testCase.verifyEqual(omega, 150 * ones(4, 1), "AbsTol", 1e-12);
            testCase.verifyEqual(thrust, 0.19234 * ones(4, 1), "AbsTol", 1e-5);
        end

        function hoverCommandHoldsWeight(testCase)
            p = propulsionMotorTest.params();
            s = propulsion.motorStepInit(p, 769.43 * ones(4, 1));
            [~, thrust, ~] = propulsion.motorStep(769.43 * ones(4, 1), s, p, testCase.Dt);
            testCase.verifyEqual(thrust, 5.0610 * ones(4, 1), "AbsTol", 1e-3);
            testCase.verifyEqual(sum(thrust), 2.0643 * 9.80665, "AbsTol", 2e-2, "four rotors carry the x500 weight");
        end

        function commandAboveMaxClampsAtMax(testCase)
            [omega, thrust] = testCase.settle(150, 1500, 1);
            testCase.verifyEqual(omega, 1000 * ones(4, 1), "AbsTol", 1e-12);
            testCase.verifyEqual(thrust, 8.54858e-06 * 1e6 * ones(4, 1), "AbsTol", 1e-9, "thrust follows the clamped speed");
        end

        function negativeCommandClampsAtZero(testCase)
            [omega, thrust] = testCase.settle(100, -500, 1);
            testCase.verifyEqual(omega, zeros(4, 1));
            testCase.verifyEqual(thrust, zeros(4, 1));
        end

        function disarmedZeroDecaysWithTauDown(testCase)
            testCase.verifyEqual(testCase.settle(150, 0, 0.025), 150 * exp(-1) * ones(4, 1), "AbsTol", 1e-9);   % 55.18
            testCase.verifyEqual(testCase.settle(150, 0, 2), zeros(4, 1), "AbsTol", 1e-9);
        end

        function stepIsExactAtAnyDt(testCase)
            p = propulsionMotorTest.params();
            ref = [1000; 150; 700; 0];
            start = [150; 1000; 300; 600];
            steps = [0.00025, 0.001, 0.0025, 0.0125, 0.025];   % all divide 25 ms
            results = zeros(4, numel(steps));
            for c = 1:numel(steps)
                dt = steps(c);
                s = propulsion.motorStepInit(p, start);
                for k = 1:round(0.025 / dt)
                    [omega, ~, s] = propulsion.motorStep(ref, s, p, dt);
                end
                results(:, c) = omega;
            end
            for c = 1:numel(steps) - 1
                testCase.verifyEqual(results(:, c), results(:, end), "AbsTol", 1e-9, sprintf("dt %g s", steps(c)));
            end
            testCase.verifyEqual(results(1, end), 1000 - 850 * exp(-2), "AbsTol", 1e-9, "closed form, rotor 1 (up, 2 tau_up)");
        end

        function commandReversalSwitchesTheTimeConstant(testCase)
            % Spin up for one tau_up, then command the floor: the same rotor now follows tau_down.
            p = propulsionMotorTest.params();
            s = propulsion.motorStepInit(p, 150 * ones(4, 1));
            [omega, ~, s] = propulsion.motorStep(1000 * ones(4, 1), s, p, 0.0125);
            [omega2, ~, ~] = propulsion.motorStep(150 * ones(4, 1), s, p, 0.025);
            testCase.verifyEqual(omega, (1000 - 850 * exp(-1)) * ones(4, 1), "AbsTol", 1e-9);
            testCase.verifyEqual(omega2, (150 + (omega(1) - 150) * exp(-1)) * ones(4, 1), "AbsTol", 1e-9);
        end

        function clampedStateDoesNotWindUp(testCase)
            % The stored speed is the clamped one: after saturating high, a lower command acts from 1000 at once;
            % after saturating at 0, a higher command acts from 0.
            p = propulsionMotorTest.params();
            s = propulsion.motorStepInit(p, 150 * ones(4, 1));
            for k = 1:4000
                [~, ~, s] = propulsion.motorStep(1500 * ones(4, 1), s, p, 0.00025);
            end
            testCase.verifyEqual(s.omega_rad_s, 1000 * ones(4, 1), "AbsTol", 1e-12);
            [omega, ~, ~] = propulsion.motorStep(500 * ones(4, 1), s, p, 0.025);
            testCase.verifyEqual(omega, (500 + 500 * exp(-1)) * ones(4, 1), "AbsTol", 1e-9);

            s = propulsion.motorStepInit(p, 100 * ones(4, 1));
            for k = 1:4000
                [~, ~, s] = propulsion.motorStep(-500 * ones(4, 1), s, p, 0.00025);
            end
            testCase.verifyEqual(s.omega_rad_s, zeros(4, 1));
            [omega, ~, ~] = propulsion.motorStep(500 * ones(4, 1), s, p, 0.0125);
            testCase.verifyEqual(omega, 500 * (1 - exp(-1)) * ones(4, 1), "AbsTol", 1e-9);
        end

        function rotorsAreIndependent(testCase)
            p = propulsionMotorTest.params();
            s = propulsion.motorStepInit(p);
            [omega, ~, ~] = propulsion.motorStep([0; 400; 0; 0], s, p, 0.0125);
            testCase.verifyEqual(omega, [0; 400 * (1 - exp(-1)); 0; 0], "AbsTol", 1e-9);
        end

        function startsDisarmedAtZero(testCase)
            s = propulsion.motorStepInit(propulsionMotorTest.params());
            testCase.verifyEqual(s.omega_rad_s, zeros(4, 1));
        end

        function badInputIsRejected(testCase)
            p = propulsionMotorTest.params();
            s = propulsion.motorStepInit(p);
            ref = 150 * ones(4, 1);
            testCase.verifyError(@() propulsion.motorStep(ref(1:3), s, p, 0.00025), "propulsion:input");
            testCase.verifyError(@() propulsion.motorStep([ref(1:3); NaN], s, p, 0.00025), "propulsion:input");
            testCase.verifyError(@() propulsion.motorStep(single(ref), s, p, 0.00025), "propulsion:input");
            testCase.verifyError(@() propulsion.motorStep(ref, s, p, 0), "propulsion:input");
            testCase.verifyError(@() propulsion.motorStep(ref, s, p, NaN), "propulsion:input");
            testCase.verifyError(@() propulsion.motorStep(ref, struct("omega_rad_s", 1), p, 0.00025), "propulsion:input");
            testCase.verifyError(@() propulsion.motorStep(ref, s, rmfield(p, "time_constant_up_s"), 0.00025), "propulsion:params");
            q = p; q.time_constant_down_s = 0;
            testCase.verifyError(@() propulsion.motorStep(ref, s, q, 0.00025), "propulsion:params");
            q = p; q.SIM_GZ_EC_MAX = NaN;
            testCase.verifyError(@() propulsion.motorStep(ref, s, q, 0.00025), "propulsion:params");
            testCase.verifyError(@() propulsion.motorStepInit(p, [1; 2; 3]), "propulsion:input");
            testCase.verifyError(@() propulsion.motorStepInit(p, [1; 2; 3; 1001]), "propulsion:input");
            testCase.verifyError(@() propulsion.motorStepInit(p, [1; 2; 3; -1]), "propulsion:input");
            testCase.verifyError(@() propulsion.motorStepInit(p, [1; 2; 3; NaN]), "propulsion:input");
            testCase.verifyError(@() propulsion.motorStepInit(struct("x", 1), ones(4, 1)), "propulsion:params");
            for badMax = {0, -1, NaN, [1000 1000], single(1000)}
                q = p; q.SIM_GZ_EC_MAX = badMax{1};
                testCase.verifyError(@() propulsion.motorStepInit(q, ones(4, 1)), "propulsion:params");
            end
            testCase.verifyError(@() propulsion.motorStepInit([p p], ones(4, 1)), "propulsion:params");
            for bad = {NaN, Inf, 1 + 1i, single(1)}
                t = struct("omega_rad_s", [150; bad{1}; 150; 150]);   % NaN or non-double speed in the state
                testCase.verifyError(@() propulsion.motorStep(ref, t, p, 0.00025), "propulsion:input");
            end
            testCase.verifyError(@() propulsion.motorStep(ref, [s s], p, 0.00025), "propulsion:input");
            testCase.verifyError(@() propulsion.motorStep(ref, s, [p p], 0.00025), "propulsion:params");
        end

        function parametersComeFromTheConfigFiles(testCase)
            p = propulsionMotorTest.params();
            testCase.verifyEqual(p.time_constant_up_s, 0.0125);
            testCase.verifyEqual(p.time_constant_down_s, 0.025);
            testCase.verifyEqual(p.SIM_GZ_EC_MAX, 1000);
            testCase.verifyEqual(p.motor_thrust_coeff_n_s2, 8.54858e-06);
        end
    end

    methods (Access = private)
        function [omega, thrust] = settle(testCase, start, ref, duration)
            % All four rotors from `start` towards `ref` for `duration`, in steps of the 0.25 ms base step.
            p = propulsionMotorTest.params();
            s = propulsion.motorStepInit(p, start * ones(4, 1));
            for k = 1:round(duration / testCase.Dt)
                [omega, thrust, s] = propulsion.motorStep(ref * ones(4, 1), s, p, testCase.Dt);
            end
        end
    end

    methods (Static, Access = private)
        function p = params()
            % The inputs of motorStep: motor dynamics and output range (config/vehicle/motor_params.m) and the
            % thrust coefficient (config/vehicle/rigid_body_params.m).
            m = motor_params().motor_params;
            r = rigid_body_params().rigid_body_params;
            p = struct("time_constant_up_s", m.time_constant_up_s, "time_constant_down_s", m.time_constant_down_s, ...
                "SIM_GZ_EC_MAX", m.SIM_GZ_EC_MAX, "motor_thrust_coeff_n_s2", r.motor_thrust_coeff_n_s2);
        end
    end
end
