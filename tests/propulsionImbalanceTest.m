classdef propulsionImbalanceTest < matlab.unittest.TestCase
    % Propeller imbalance (issue #153, docs/PLANT_ARCHITECTURE.md 7.2 L3), alone and in the rotor group.
    %   F = m_u r_u omega^2 [cos(psi + phase) e1 + sin(psi + phase) e2], psi_dot = s omega, e1 x e2 = thrust axis.
    % Constants typed here: propeller mass 0.016077 kg, balance grade 6.3 mm/s, so r_u = 6.3e-3 / 769.4 m at hover speed.

    properties (Constant)
        Dt = 0.00025;
        Mass = 0.016077;
        Radius = 6.3e-3 / 769.4;
        Up = [0; 0; -1];
    end

    methods (TestClassSetup)
        function addFolders(testCase)
            root = fileparts(fileparts(mfilename("fullpath")));
            for folder = ["src", "tools", "config/vehicle"]
                testCase.applyFixture(matlab.unittest.fixtures.PathFixture(fullfile(root, folder)));
            end
        end
    end

    methods (Test)
        function amplitudeIsTheCentrifugalForce(testCase)
            % 0.016077 kg * 8.188e-6 m * (769.4 rad/s)^2 = 0.0779 N at any angle and axis, always in the rotor plane.
            stream = RandStream("mt19937ar", "Seed", 153);
            axes = [testCase.Up, [1; 0; 0], [-1; 0; 0], [0; 1; 0], [0.6; 0; -0.8], [0.95; 0; -sqrt(1 - 0.95^2)]];
            for a = axes
                for k = 1:50
                    omega = 1000 * rand(stream);
                    f = propulsion.imbalanceForce(2 * pi * rand(stream), omega, a, testCase.Mass, testCase.Radius, 6 * rand(stream));
                    testCase.verifyEqual(sqrt(sum(f.^2)), testCase.Mass * testCase.Radius * omega^2, "RelTol", 1e-9);
                    testCase.verifyEqual(sum(f .* a), 0, "AbsTol", 1e-15);
                end
            end
            f = propulsion.imbalanceForce(0, 769.4, testCase.Up, testCase.Mass, testCase.Radius, 0);
            testCase.verifyEqual(f(1), 0.07792875594, "RelTol", 1e-9);
            testCase.verifyEqual(f(2:3), [0; 0]);
        end

        function directionFollowsTheSpin(testCase)
            % Upright rotor seen from above: angle 0 points forward (+x). A CCW rotor (+1) then goes to the left (-y),
            % a CW rotor (-1) to the right (+y). A quarter turn at 100 rad/s takes pi/200 s.
            quarter = pi / 200;
            left = propulsion.rotorAngleStep(0, 100, 1, quarter);
            right = propulsion.rotorAngleStep(0, 100, -1, quarter);
            testCase.verifyEqual(propulsion.imbalanceForce(left, 100, testCase.Up, 1, 1e-4, 0), [0; -1; 0], "AbsTol", 1e-12);
            testCase.verifyEqual(propulsion.imbalanceForce(right, 100, testCase.Up, 1, 1e-4, 0), [0; 1; 0], "AbsTol", 1e-12);
            % The phase adds to the angle: a mass a quarter turn ahead starts on the left.
            testCase.verifyEqual(propulsion.imbalanceForce(0, 100, testCase.Up, 1, 1e-4, pi / 2), [0; -1; 0], "AbsTol", 1e-12);
        end

        function positiveAngleTurnsAboutTheThrustAxis(testCase)
            for a = [testCase.Up, [1; 0; 0], [0; 1; 0], [0.6; 0; -0.8]]
                f0 = propulsion.imbalanceForce(0.3, 100, a, 1, 1e-4, 0);
                f1 = propulsion.imbalanceForce(0.3 + pi / 2, 100, a, 1, 1e-4, 0);
                testCase.verifyEqual(cross(f0, f1), a, "AbsTol", 1e-12);
            end
        end

        function angleZeroIsBodyXInTheRotorPlane(testCase)
            % Axis (0.6, 0, -0.8): body x in the plane is (0.8, 0, 0.6). Axis close to body x: body y instead.
            f = propulsion.imbalanceForce(0, 100, [0.6; 0; -0.8], 1, 1e-4, 0);
            testCase.verifyEqual(f, [0.8; 0; 0.6], "AbsTol", 1e-12);
            f = propulsion.imbalanceForce(0, 100, [0.95; 0; -sqrt(1 - 0.95^2)], 1, 1e-4, 0);
            testCase.verifyEqual(f, [0; 1; 0], "AbsTol", 1e-12);
        end

        function angleIntegratesAndStaysInOneTurn(testCase)
            % 4000 steps at 769.4 rad/s = 1 s: 769.4 rad = 122 turns + 2.8509... rad.
            for spin = [1, -1]
                angle = 0;
                for k = 1:4000
                    angle = propulsion.rotorAngleStep(angle, 769.4, spin, testCase.Dt);
                    testCase.assertTrue(angle >= 0 && angle < 2 * pi);
                end
                testCase.verifyEqual([cos(angle), sin(angle)], [cos(769.4), spin * sin(769.4)], "AbsTol", 1e-9);
            end
            testCase.verifyEqual(propulsion.rotorAngleStep(1.25, 0, 1, testCase.Dt), 1.25, "a stopped rotor keeps its angle");
            testCase.verifyEqual(propulsion.rotorAngleStep(0, 1e-16, -1, 1), 0, "mod rounds this one up to 2 pi");
        end

        function zeroImbalanceKeepsTheCurrentLevelBitForBit(testCase)
            entries = rotor_params();
            pr = entries.p_rotor;
            pp = entries.p_propulsion;
            pp.level.propeller = propulsion.PropellerModel.gzFull;   % with in-plane forces from the air velocity
            env = struct("air_density_kg_m3", 1.225, "air_velocity_frd_m_s", [3; 1; 0], "body_rates_frd_rad_s", zeros(3, 1), ...
                "height_agl_m", 10, "down_axis_frd", [0; 0; 1]);
            s = propulsion.rotorArrayStepInit(pr, [150; 1000; 500; 0]);
            angle = zeros(1, 4);
            for k = 1:200
                ref = [500 + 400 * sin(0.05 * k + [0; 1.5; 3]); zeros(13, 1)];   % rotor 4 stopped
                [w, tel, s] = propulsion.rotorArrayStep(ref, s, env, struct("bus_voltage_v", 14.8), pr, pp, testCase.Dt);
                for i = 1:4
                    omega = tel.rotor_speed_rad_s(i);
                    angle(i) = propulsion.rotorAngleStep(angle(i), omega, pr(i).spin_dir, testCase.Dt);
                    noMass = propulsion.imbalanceForce(angle(i), omega, pr(i).axis_frd, 0, testCase.Radius, 0.4);
                    noRadius = propulsion.imbalanceForce(angle(i), omega, pr(i).axis_frd, testCase.Mass, 0, 0.4);
                    testCase.assertEqual(w.force_frd_n(:, i) + noMass, w.force_frd_n(:, i));
                    testCase.assertEqual(w.force_frd_n(:, i) + noRadius, w.force_frd_n(:, i));
                end
            end
        end

        function spectrumPeaksAtTheRotorFrequency(testCase)
            % 1 s at 4 kHz: bins of 1 Hz. 769.4 rad/s = 122.45 Hz, between two bins.
            n = 4000;
            force = zeros(1, n);
            angle = 0;
            for k = 1:n
                angle = propulsion.rotorAngleStep(angle, 769.4, -1, testCase.Dt);
                f = propulsion.imbalanceForce(angle, 769.4, testCase.Up, testCase.Mass, testCase.Radius, 0);
                force(k) = f(1) + 1i * f(2);   % CW seen from above: +x to +y, a positive frequency
            end
            spectrum = abs(fft(force));
            [~, peak] = max(spectrum);
            testCase.verifyLessThanOrEqual(abs((peak - 1) - 769.4 / (2 * pi)), 1);
        end

        function oneUnbalancedRotorShakesTheBody(testCase)
            % Rotor 1 (front right, r = (0.174, 0.174, -0.06)), mass forward: F = (F, 0, 0), torque r x F = (0, -0.06 F, -0.174 F).
            entries = rotor_params();
            body = rigid_body_params().rigid_body_params;
            F = testCase.Mass * testCase.Radius * 769.4^2;
            wrench = struct("force_frd_n", NaN(3, 12), "moment_frd_nm", NaN(3, 12));
            wrench.force_frd_n(:, 1:4) = 0;
            wrench.moment_frd_nm(:, 1:4) = 0;
            testCase.assertEqual(entries.p_rotor(1).position_frd_m, [0.174; 0.174; -0.06]);
            wrench.force_frd_n(:, 1) = propulsion.imbalanceForce(0, 769.4, testCase.Up, testCase.Mass, testCase.Radius, 0);
            none = struct("force_frd_n", zeros(3, 1), "torque_frd_nm", zeros(3, 1));
            [force, torque] = plant.wrenchSum(wrench, entries.p_rotor, none, none);
            dx = plant.rigidBodyDerivative([zeros(6, 1); 1; zeros(6, 1)], force, torque, body);
            testCase.verifyEqual(dx(4:6), [F / body.mass_kg; 0; body.gravity_m_s2], "AbsTol", 1e-12);
            testCase.verifyEqual(dx(11:13), body.inertia_kg_m2 \ [0; -0.06 * F; -0.174 * F], "AbsTol", 1e-12);
        end

        function theGroupTurnsTheForceWithTheRotor(testCase)
            % 1000 steps at a constant 769.4 rad/s against the same group without imbalance: 0.016077 kg * 6.3e-3 m/s *
            % 769.4 rad/s = 0.0779 N on each hub, in the rotor plane, at the angle s omega k dt + phase of each rotor.
            % CCW from above turns +x to -y.
            [pr, pp] = propulsionImbalanceTest.params();
            on = pp;
            on.imbalance = true;
            F = testCase.Mass * testCase.Radius * 769.4^2;
            phase = 2.4 * (0:3);
            s = propulsion.rotorArrayStepInit(pr, 769.4);
            n = 1000;
            force = zeros(3, 4, n);
            [plain, ~, unchanged] = propulsionImbalanceTest.step(s, pr, pp);
            testCase.verifyEqual([unchanged.rotor_angle_rad], zeros(1, 12), "switch off: the angle is not integrated");
            for k = 1:n
                [w, tel, s] = propulsionImbalanceTest.step(s, pr, on);
                force(:, :, k) = w.force_frd_n(:, 1:4) - plain.force_frd_n(:, 1:4);
                testCase.assertEqual(w.moment_frd_nm, plain.moment_frd_nm);
            end
            testCase.verifyEqual(tel.rotor_speed_rad_s(1:4), 769.4 * ones(4, 1), "AbsTol", 1e-9);
            testCase.verifyEqual(force(3, :, :), zeros(1, 4, n));
            testCase.verifyEqual(squeeze(sqrt(sum(force .^ 2, 1))), F * ones(4, n), "RelTol", 1e-9);
            angle = [pr.spin_dir]' * (769.4 * testCase.Dt * (1:n)) + phase';
            testCase.verifyEqual(squeeze(force(1, :, :)), F * cos(angle), "AbsTol", 1e-10);
            testCase.verifyEqual(squeeze(force(2, :, :)), -F * sin(angle), "AbsTol", 1e-10);
            [~, peak] = max(abs(fft(squeeze(force(1, 2, :) - 1i * force(2, 2, :)))));   % 0.25 s: bins of 4 Hz, from -2 kHz
            frequency = mod((peak - 1) * 4 + 2000, 4000) - 2000;
            testCase.verifyLessThanOrEqual(abs(frequency - pr(2).spin_dir * 769.4 / (2 * pi)), 4);
        end

        function zeroMassEqualsSwitchOff(testCase)
            [pr, pp] = propulsionImbalanceTest.params();
            on = pp;
            on.imbalance = true;
            for speed = [0, 769.4]
                s = propulsion.rotorArrayStepInit(pr, speed);
                off = propulsionImbalanceTest.step(s, pr, pp);
                for name = ["imbalance_mass_kg", "imbalance_radius_m"]
                    zero = pr;
                    [zero.(name)] = deal(0);
                    wrench = propulsionImbalanceTest.step(s, zero, on);
                    testCase.verifyEqual(num2hex(wrench.force_frd_n), num2hex(off.force_frd_n), "every bit, also of a -0");
                    testCase.verifyEqual(num2hex(wrench.moment_frd_nm), num2hex(off.moment_frd_nm));
                end
            end
        end

        function badParametersAreRejectedWhenSwitchedOn(testCase)
            [pr, pp] = propulsionImbalanceTest.params();
            step = @(pr, pp) propulsionImbalanceTest.step(propulsion.rotorArrayStepInit(pr, 100), pr, pp);
            step(rmfield(pr, "imbalance_mass_kg"), pp);   % off: not read
            pp.imbalance = true;
            for name = ["imbalance_mass_kg", "imbalance_radius_m", "imbalance_phase_rad"]
                testCase.verifyError(@() step(rmfield(pr, name), pp), "propulsion:params", name);
            end
            s = propulsion.rotorArrayStepInit(pr, 100);
            s(2).rotor_angle_rad = NaN;
            testCase.verifyError(@() propulsionImbalanceTest.step(s, pr, pp), "propulsion:input");
            for change = {"imbalance_mass_kg", -1; "imbalance_mass_kg", Inf; "imbalance_radius_m", -1; "imbalance_radius_m", NaN; ...
                     "imbalance_phase_rad", Inf; "axis_frd", [0; 0; -2]}'
                bad = pr;
                bad(3).(change{1}) = change{2};
                testCase.verifyError(@() step(bad, pp), "propulsion:params", change{1});
            end
        end

        function trimLeavesTheRotatingForceOut(testCase)
            [~, pp] = propulsionImbalanceTest.params();
            before = trim_hover(struct());
            pp.imbalance = true;
            after = trim_hover(struct("propulsion", pp));
            testCase.verifyEqual(after.rotor_speed_rad_s, before.rotor_speed_rad_s);
            testCase.verifyEqual(after.p, before.p);
        end
    end

    methods (Static)
        function [pr, pp] = params()
            entries = rotor_params();
            pr = entries.p_rotor;
            pp = entries.p_propulsion;
        end

        function [wrench, telemetry, s] = step(s, pr, pp)
            % Command equal to the speed: the speed stays.
            air = struct("air_density_kg_m3", 1.225, "air_velocity_frd_m_s", zeros(3, 1), "body_rates_frd_rad_s", zeros(3, 1), ...
                "height_agl_m", 10, "down_axis_frd", [0; 0; 1]);
            command = zeros(16, 1);
            command(1:4) = [s(1:4).omega_rad_s];
            [wrench, telemetry, s] = propulsion.rotorArrayStep(command, s, air, struct("bus_voltage_v", 14.8), pr, pp, 0.00025);
        end
    end
end
