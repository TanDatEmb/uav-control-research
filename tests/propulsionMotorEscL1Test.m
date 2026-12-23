classdef propulsionMotorEscL1Test < matlab.unittest.TestCase
    % DC motor (level dcMotor) and closed-loop speed ESC (level governor), issue #86. Not wired into the rotor group yet.
    %   Equations: docs/PLANT_ARCHITECTURE.md 7.3 and 7.4 L1. Constants typed here, not read from config.

    properties (Constant)
        KQ = 0.016 * 8.54858e-6;       % N m s^2
        HOVER = 769.4325725;           % rad/s, sqrt(m g / (4 k_F)), m 2.0643 kg
        TAU = 0.0125;                  % s, gz tau_up
        V = 14.8;                      % V
        DT = 0.00025;                  % s
        KT = 0.010379670;              % N m/A, 60 / (2 pi 920)
    end

    methods (TestClassSetup)
        function addFolders(testCase)
            root = fileparts(fileparts(mfilename("fullpath")));
            testCase.applyFixture(matlab.unittest.fixtures.PathFixture(fullfile(root, "src")));
        end
    end

    methods (Test)
        function calibrationHandValues(testCase)
            % J_r / tau = 2.557292e-3, 2 k_Q omega_h = 2.104822e-4, K_t^2 / R_m = 1.077376e-3 (N m s), so
            % K_p = 1.269434e-3 * 0.1 / (K_t 14.8) = 8.26352e-4; K_i = K_p / 0.0625.
            m = testCase.motor();
            testCase.verifyEqual(m.torque_constant_nm_a, testCase.KT, "RelTol", 1e-7);
            testCase.verifyEqual(m.governor_kp, 8.26352e-4, "RelTol", 1e-5);
            testCase.verifyEqual(m.governor_ki, 8.26352e-4 / 0.0625, "RelTol", 1e-5);
            testCase.verifyEqual(m.esc_current_max_a, 20);
            light = testCase.motor("rotor_inertia_kg_m2", 1.59830743e-5);
            testCase.verifyEqual([light.governor_kp, light.governor_ki], [0, 0], "a negative gain would be unstable");
        end

        function currentHandValues(testCase)
            m = testCase.motor();
            % (0.6 * 14.8 - K_t 769.4325725) / 0.1 = 8.93544 A
            [im, ib] = propulsion.dcMotorCurrent(0.6, false, 14.8, testCase.HOVER, m);
            testCase.verifyEqual(im, (8.88 - testCase.KT * testCase.HOVER) / 0.1, "RelTol", 1e-6);
            testCase.verifyEqual(ib * 14.8, 0.6 * 14.8 * im, "RelTol", 1e-14, "lossless: V_bus i_bat = d V_bus i_m");
            [im, ib] = propulsion.dcMotorCurrent(0.3, false, 14.8, 1000, m);
            testCase.verifyLessThan([im, ib], 0, "braking returns energy to the bus");
            [im, ib] = propulsion.dcMotorCurrent(0.3, false, 14.8, 1000, testCase.motor("esc_braking", false));
            testCase.verifyEqual([im, ib], [0, 0]);
            [im, ib] = propulsion.dcMotorCurrent(0, true, 14.8, 1000, m);
            testCase.verifyEqual([im, ib], [0, 0], "a coasting ESC does not brake");
        end

        function steadySpeedIsTheAnalyticRoot(testCase)
            % d V = K_e omega + R_m (k_Q omega^2 / K_t + i_0)
            m = testCase.motor();
            for d = [0.15, 0.595, 1]
                for v = [11, 14.8, 16.8]
                    omega = 700;
                    for k = 1:8000
                        omega = propulsion.dcMotorSpeedStep(omega, d, false, v, testCase.KQ, m, testCase.DT);
                    end
                    a = 0.1 * testCase.KQ / m.torque_constant_nm_a;
                    b = m.torque_constant_nm_a;
                    c = 0.1 * 0.4 - d * v;
                    testCase.verifyEqual(omega, (-b + sqrt(b^2 - 4 * a * c)) / (2 * a), "AbsTol", 1e-9);
                end
            end
        end

        function rk4IsFourthOrder(testCase)
            % Constant duty: domega/dt = -(k_Q/J)(omega - r1)(omega - r2), so
            % (omega - r1)/(omega - r2) = z0 exp(-(k_Q/J)(r1 - r2) t).
            m = testCase.motor();
            kt = m.torque_constant_nm_a;
            a = testCase.KQ;
            b = kt^2 / 0.1;
            c = kt * (0.4 - 0.7 * 14.8 / 0.1);
            r1 = (-b + sqrt(b^2 - 4 * a * c)) / (2 * a);
            r2 = (-b - sqrt(b^2 - 4 * a * c)) / (2 * a);
            T = 0.032;
            z = (300 - r1) / (300 - r2) * exp(-a / m.rotor_inertia_kg_m2 * (r1 - r2) * T);
            exact = (r1 - r2 * z) / (1 - z);
            err = zeros(1, 3);
            for j = 1:3
                n = 4 * 2^(j - 1);
                omega = 300;
                for k = 1:n
                    omega = propulsion.dcMotorSpeedStep(omega, 0.7, false, 14.8, testCase.KQ, m, T / n);
                end
                err(j) = abs(omega - exact);
            end
            testCase.verifyEqual(err(1:2) ./ err(2:3), [16, 16], "RelTol", 0.2);
        end

        function coastDownLosesTheFrictionAndDragWork(testCase)
            % Energy J omega^2 / 2 lost = integral of (Q + Q_f) omega dt (Simpson over pairs of steps), before standstill.
            m = testCase.motor();
            omega = zeros(1, 2001);
            omega(1) = 1000;
            for k = 1:2000
                omega(k + 1) = propulsion.dcMotorSpeedStep(omega(k), 0, true, 14.8, testCase.KQ, m, testCase.DT);
            end
            testCase.assertGreaterThan(omega(end), 100);
            power = (testCase.KQ * omega.^2 + m.torque_constant_nm_a * 0.4) .* omega;
            weights = [1, repmat([4, 2], 1, 999), 4, 1] * testCase.DT / 3;
            lost = m.rotor_inertia_kg_m2 / 2 * (omega(1)^2 - omega(end)^2);
            testCase.verifyEqual(weights * power', lost, "RelTol", 1e-6);
        end

        function speedIsNeverNegativeAndFrictionHoldsAtRest(testCase)
            m = testCase.motor();
            omega = 60;
            for k = 1:4000
                omega = propulsion.dcMotorSpeedStep(omega, 0, false, 14.8, testCase.KQ, m, testCase.DT);
                testCase.assertGreaterThanOrEqual(omega, 0);
            end
            testCase.verifyEqual(omega, 0);
            % At rest i_m = d V / R_m: 0.39 A does not overcome i_0 = 0.4 A, 0.41 A does.
            testCase.verifyEqual(propulsion.dcMotorSpeedStep(0, 0.039 / 14.8, false, 14.8, testCase.KQ, m, testCase.DT), 0);
            testCase.verifyGreaterThan( ...
                propulsion.dcMotorSpeedStep(0, 0.041 / 14.8, false, 14.8, testCase.KQ, m, testCase.DT), 0);
        end

        function smallStepHasTheGzTimeConstant(testCase)
            [omega, ~] = testCase.fly(700, 750, 2, testCase.motor());
            testCase.verifyEqual(testCase.time63(omega, 700, 750), 0.0125, "RelTol", 0.1);
            % The slow pole of the PI governor (about 0.13 s) sets the last digits: 9e-4 rad/s after 1 s, 1e-7 after 2 s.
            testCase.verifyEqual(omega(end), 750, "AbsTol", 1e-6);
            testCase.verifyLessThan((max(omega) - 750) / 50, 0.1);   % about 7 % by design (Owner 2026-12-23)
        end

        function gainsReproduceTheTimeConstantForOtherInertias(testCase)
            % K_p sets tau_up at hover, so this runs without the integrator (its overshoot shortens the 63 % time);
            % 5 rad/s, so that no current limit acts. At 0.5 K_p is 0 and the open loop has 12.4 ms.
            for scale = [0.5, 0.75, 1, 3]
                m = testCase.motor("rotor_inertia_kg_m2", scale * 3.196615e-5);
                testCase.verifyEqual(m.governor_kp > 0, scale > 0.5);
                m.governor_ki = 0;
                [omega, im] = testCase.fly(767, 772, 0.2, m);
                testCase.verifyEqual(testCase.time63(omega, 767, 772), 0.0125, "RelTol", 0.02);
                testCase.verifyLessThan(max(im), 19);
            end
        end

        function currentLimitsHoldInLargeSteps(testCase)
            m = testCase.motor();
            [~, im] = testCase.fly(150, 1000, 0.3, m);
            testCase.verifyEqual(max(im), 20, "AbsTol", 1e-9);
            [~, im] = testCase.fly(1000, 150, 0.3, m);
            testCase.verifyEqual(min(im), -20, "AbsTol", 1e-9);
            m = testCase.motor("esc_braking", false);
            [omega, im] = testCase.fly(1000, 769, 0.5, m);
            testCase.verifyGreaterThanOrEqual(min(im), 0);
            testCase.verifyLessThan((769 - min(omega)) / 231, 0.05, "integrator held while the current is held at 0");
            testCase.verifyEqual(omega(end), 769, "AbsTol", 0.5);
        end

        function dutyStaysInRangeAtOverspeed(testCase)
            % 1200 rad/s at 10 V: K_e omega - R_m 20 = 10.46 V is above the bus voltage, so the duty stops at 1.
            m = testCase.motor();
            [duty, ~, integrator] = propulsion.escGovernorStep(500, 1200, 0, 10, 1000, testCase.KQ, m, testCase.DT);
            testCase.verifyEqual([duty, integrator], [1, 0]);
            % 50 rad/s at 14.8 V: K_e omega - R_m 20 is negative, so the duty stops at 0 for a large negative integrator.
            duty = propulsion.escGovernorStep(150, 50, -1, 14.8, 1000, testCase.KQ, m, testCase.DT);
            testCase.verifyEqual(duty, 0);
        end

        function noWindUpOverLargeSteps(testCase)
            m = testCase.motor();
            [up, ~, integrator] = testCase.fly(150, 1000, 0.5, m);
            testCase.verifyLessThan((max(up) - 1000) / 850, 0.05);
            testCase.verifyEqual(up(end), 1000, "AbsTol", 0.5);
            down = testCase.fly(up(end), 769, 0.5, m, testCase.V, integrator);
            testCase.verifyLessThan((769 - min(down)) / 231, 0.05);
            testCase.verifyEqual(down(end), 769, "AbsTol", 0.5);
        end

        function lowBusVoltageLimitsTheSpeed(testCase)
            % 11 V, full duty: (-K_e + sqrt(K_e^2 + 4 (R_m k_Q / K_t)(11 - 0.04))) / (2 R_m k_Q / K_t) = 943.01 rad/s.
            [omega, ~, integrator] = testCase.fly(900, 1000, 0.6, testCase.motor(), 11);
            testCase.verifyEqual(omega(end), 943.01, "AbsTol", 0.01);
            testCase.verifyEqual(integrator, 0, "held while the duty is at 1");
        end

        function commandIsLimitedAndZeroCoasts(testCase)
            m = testCase.motor();
            args = {0.02, 14.8, 1000, testCase.KQ, m, testCase.DT};
            testCase.verifyEqual(propulsion.escGovernorStep(1200, 990, args{:}), ...
                propulsion.escGovernorStep(1000, 990, args{:}));
            for command = [0, -5]
                [duty, coasting, integrator] = propulsion.escGovernorStep(command, 800, args{:});
                testCase.verifyEqual([duty, integrator], [0, 0]);
                testCase.verifyTrue(coasting);
                [im, ib] = propulsion.dcMotorCurrent(duty, coasting, 14.8, 800, m);
                testCase.verifyEqual([im, ib], [0, 0], "esc_braking is on");
            end
            [~, coasting] = propulsion.escGovernorStep(150, 800, args{:});
            testCase.verifyFalse(coasting);
        end

        function integratorTakesUpAnUnknownLoad(testCase)
            % Drag torque 20 % above the k_Q of the feedforward: the governor still reaches the reference.
            m = testCase.motor();
            omega = testCase.HOVER;
            integrator = 0;
            for k = 1:12000
                [duty, coasting, integrator] = propulsion.escGovernorStep(testCase.HOVER, omega, integrator, ...
                    14.8, 1000, testCase.KQ, m, testCase.DT);
                omega = propulsion.dcMotorSpeedStep(omega, duty, coasting, 14.8, 1.2 * testCase.KQ, m, testCase.DT);
            end
            testCase.verifyEqual(omega, testCase.HOVER, "AbsTol", 1e-6);
            % Extra current 0.2 k_Q omega^2 / K_t = 1.56026 A needs 0.1 * 1.56026 / 14.8 = 0.0105423 duty.
            testCase.verifyEqual(integrator, 0.0105423, "AbsTol", 1e-6);
        end
    end

    methods
        function m = motor(testCase, name, value)
            data = struct("motor_kv_rpm_v", 920, "winding_resistance_ohm", 0.1, "no_load_current_a", 0.4, ...
                "rotor_inertia_kg_m2", 3.196615e-5, "esc_current_max_a", 20, "esc_brake_current_max_a", 20, ...
                "esc_braking", true);
            if nargin > 1
                data.(name) = value;
            end
            m = propulsion.escMotorCalibration(data, testCase.KQ, testCase.HOVER, testCase.TAU, testCase.V);
        end

        function [omega, im, integrator] = fly(testCase, from, command, duration, m, voltage, integrator)
            % Closed loop from speed from: speed and motor current at every step.
            if nargin < 6
                voltage = testCase.V;
            end
            if nargin < 7
                integrator = 0;
            end
            n = round(duration / testCase.DT);
            omega = zeros(1, n);
            im = zeros(1, n);
            w = from;
            for k = 1:n
                [duty, coasting, integrator] = propulsion.escGovernorStep(command, w, integrator, voltage, 1000, ...
                    testCase.KQ, m, testCase.DT);
                im(k) = propulsion.dcMotorCurrent(duty, coasting, voltage, w, m);
                w = propulsion.dcMotorSpeedStep(w, duty, coasting, voltage, testCase.KQ, m, testCase.DT);
                omega(k) = w;
            end
        end

        function t = time63(testCase, omega, from, to)
            level = from + (1 - exp(-1)) * (to - from);
            k = find(omega >= level, 1);
            before = [from, omega];
            t = testCase.DT * (k - 1 + (level - before(k)) / (before(k + 1) - before(k)));
        end
    end
end
