classdef propulsionBemtTest < matlab.unittest.TestCase
    % Propeller level bemt, its functions (issue #60, docs/PLANT_ARCHITECTURE.md 7.2 L2). The level in the rotor group:
    % tests/propulsionPropellerL2Test.m.
    % Constants typed here: k_F 8.54858e-06 N s^2/rad^2, k_Q = 0.016 k_F, R 0.1397 m, sigma 0.0911, a 5.7 1/rad, kappa 1.15.
    % Reference numbers: the table of 7.2 and a separate Python solution of the same equations.

    properties (Constant)
        KF = 8.54858e-6;
        KQ = 0.016 * 8.54858e-6;
        R = 0.1397;
        Hover = sqrt(2.0643076923 * 9.80665 / 4 / 8.54858e-6);   % rad/s, 769.4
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
        function calibrationGivesTheDesignValues(testCase)
            % 7.1 and 7.2: lambda_h 0.0540, theta_75 0.1484 rad, C_d0 0.0268 (0.02685).
            b = propulsionBemtTest.blade(0.0911);
            testCase.verifyEqual(b.hover_inflow_ratio, 0.0540, "AbsTol", 5e-5);
            testCase.verifyEqual(b.pitch_75_rad, 0.1484, "AbsTol", 5e-5);
            testCase.verifyEqual(b.profile_drag_coeff, 0.02685, "AbsTol", 5e-6);
        end

        function hoverEqualsL0(testCase)
            % V = 0 and rho = 1.225, also through the slow branch: thrust and torque of the rotor group at gzHover.
            entries = rotor_params();
            entries.p_propulsion.level.propeller = propulsion.PropellerModel.gzHover;
            testCase.assertEqual(entries.p_rotor(1).spin_dir, 1);
            env = struct("air_density_kg_m3", 1.225, "air_velocity_frd_m_s", zeros(3, 1), "body_rates_frd_rad_s", zeros(3, 1), ...
                "height_agl_m", 10, "down_axis_frd", [0; 0; 1]);
            for sigma = [0.064, 0.0911, 0.118]
                b = propulsionBemtTest.blade(sigma);
                for omega = [0, 0.5, 1, 150, 769.4, 1000]
                    s = propulsion.rotorArrayStepInit(entries.p_rotor, omega);
                    w = propulsion.rotorArrayStep(omega * ones(16, 1), s, env, struct("bus_voltage_v", 14.8), ...
                        entries.p_rotor, entries.p_propulsion, 0.00025);
                    [T, Q, valid] = propulsion.bemtThrustTorque(omega, 0, 0, 1.225, b);
                    testCase.verifyEqual([T; Q], [-w.force_frd_n(3, 1); w.moment_frd_nm(3, 1)], "AbsTol", 1e-10);
                    testCase.verifyTrue(valid);
                end
            end
        end

        function thrustRatiosMatchTheDesignTable(testCase)
            % Rows: climb 2 m/s, descent 1.5 m/s, forward 5 m/s, forward 10 m/s; columns sigma 0.064, 0.0911, 0.118.
            speeds = [2 0; -1.5 0; 0 5; 0 10];
            sigma = [0.064, 0.0911, 0.118];
            expected = [0.889 0.861 0.838; 1.072 1.092 1.107; 1.100 1.125 1.145; 1.284 1.358 1.417];
            hover = testCase.KF * testCase.Hover^2;
            for j = 1:3
                b = propulsionBemtTest.blade(sigma(j));
                for i = 1:4
                    T = propulsion.bemtThrustTorque(testCase.Hover, speeds(i, 1), speeds(i, 2), 1.225, b);
                    testCase.verifyEqual(T / hover, expected(i, j), "AbsTol", 1e-3);
                end
            end
        end

        function thrustAndTorqueMatchTheReferenceSolution(testCase)
            % [V_c, |v_perp|, T, Q] at hover speed, from the separate Python solution.
            reference = [2 0 4.35602340982 0.0775408221193; ...
                -1.5 0 5.5255348963 0.0829611086755; ...
                0 5 5.6934638866 0.0819940846753; ...
                1 5 5.26326516814 0.0808307346348];
            b = propulsionBemtTest.blade(0.0911);
            for row = reference'
                [T, Q] = propulsion.bemtThrustTorque(testCase.Hover, row(1), row(2), 1.225, b);
                testCase.verifyEqual([T; Q], row(3:4), "RelTol", 1e-9);
            end
        end

        function inflowSolvesTheGlauertEquation(testCase)
            % mu <= 0.3, |V_c| <= 10 m/s, 1 to 1000 rad/s, with the descent hold: converged, small residual.
            b = propulsionBemtTest.blade(0.0911);
            stream = RandStream("mt19937ar", "Seed", 60);
            for k = 1:3000
                U = 10^(3 * rand(stream)) * testCase.R;
                mu = 0.3 * rand(stream);
                lambdaC = max(20 * (rand(stream) - 0.5) / U, -0.5 * b.hover_inflow_ratio);
                [lambda, converged] = propulsion.bemtInflow(mu, lambdaC, b);
                thrustCoeff = 0.0911 * 5.7 / 2 * (b.pitch_75_rad / 3 * (1 + 1.5 * mu^2) - lambda / 2);
                residual = lambda - lambdaC - thrustCoeff / (2 * sqrt(mu^2 + lambda^2));
                testCase.assertTrue(converged);
                testCase.assertLessThan(abs(residual), 1e-12 * max(1, abs(lambdaC)));
            end
        end

        function inflowConvergesAtTheCorners(testCase)
            % Edge of the hold, hover and 10 m/s climb at 1 rad/s, each with mu 0 and 0.3; residual checked here.
            for sigma = [0.064, 0.0911, 0.118]
                b = propulsionBemtTest.blade(sigma);
                for mu = [0, 0.3]
                    for lambdaC = [-0.5 * b.hover_inflow_ratio, 0, 10 / testCase.R]
                        [lambda, converged] = propulsion.bemtInflow(mu, lambdaC, b);
                        thrustCoeff = sigma * 5.7 / 2 * (b.pitch_75_rad / 3 * (1 + 1.5 * mu^2) - lambda / 2);
                        residual = lambda - lambdaC - thrustCoeff / (2 * sqrt(mu^2 + lambda^2));
                        testCase.verifyTrue(converged);
                        testCase.verifyLessThan(abs(residual), 1e-12 * max(1, abs(lambdaC)));
                    end
                end
            end
        end

        function axialClimbMatchesTheClosedForm(testCase)
            % mu = 0: lambda_i = -lambda_c / 2 + sqrt(lambda_c^2 / 4 + C_T / 2) (momentum theory in climb).
            b = propulsionBemtTest.blade(0.0911);
            for lambdaC = [-0.02, 0, 0.01, 0.05]
                lambda = propulsion.bemtInflow(0, lambdaC, b);
                CT = propulsion.bemtCoefficients(0, lambdaC, lambda, b);
                testCase.verifyEqual(lambda - lambdaC, -lambdaC / 2 + sqrt(lambdaC^2 / 4 + CT / 2), "AbsTol", 1e-12);
            end
        end

        function thrustAndTorqueScaleWithDensity(testCase)
            b = propulsionBemtTest.blade(0.0911);
            for omega = [0.5, 769.4]
                [T, Q] = propulsion.bemtThrustTorque(omega, 0, 0, 1.225, b);
                [T2, Q2] = propulsion.bemtThrustTorque(omega, 0, 0, 0.9, b);
                testCase.verifyEqual([T2, Q2], [T, Q] * 0.9 / 1.225, "RelTol", 1e-12);
            end
        end

        function descentBelowHalfHoverInflowIsHeldAndInvalid(testCase)
            b = propulsionBemtTest.blade(0.0911);
            for omega = [300, 769.4]
                limit = -0.5 * b.hover_inflow_ratio * omega * testCase.R;   % local v_h, not the value at hover speed
                [Tlimit, Qlimit, valid] = propulsion.bemtThrustTorque(omega, limit * (1 - 1e-9), 0, 1.225, b);
                testCase.verifyTrue(valid);
                for speed = limit * [1 + 1e-9, 2, 4, 10]
                    [T, Q, valid] = propulsion.bemtThrustTorque(omega, speed, 0, 1.225, b);
                    testCase.verifyFalse(valid);
                    testCase.verifyEqual([T, Q], [Tlimit, Qlimit], "RelTol", 1e-8, "held");
                end
            end
            [T, Q, valid] = propulsion.bemtThrustTorque(0.999, -3, 4, 1.225, b);
            testCase.verifyEqual([T, Q], [testCase.KF, testCase.KQ] * 0.999^2, "RelTol", 1e-12);
            testCase.verifyTrue(valid, "below 1 rad/s the solve is skipped");
            % From 1 rad/s the solve runs: a slow descent of 0.01 m/s is beyond 0.5 v_h = 0.0038 m/s, and climb unloads.
            [~, ~, valid] = propulsion.bemtThrustTorque(1, -0.01, 0, 1.225, b);
            testCase.verifyFalse(valid);
            testCase.verifyLessThan(propulsion.bemtThrustTorque(20, 0.1, 0, 1.225, b), 0.95 * testCase.KF * 20^2);
            % The hold also acts in forward flight, with the thrust of the held climb ratio.
            held = -0.5 * b.hover_inflow_ratio * testCase.Hover * testCase.R;
            Theld = propulsion.bemtThrustTorque(testCase.Hover, held * (1 - 1e-9), 5, 1.225, b);
            [T, ~, valid] = propulsion.bemtThrustTorque(testCase.Hover, -8, 5, 1.225, b);
            testCase.verifyEqual(T, Theld, "RelTol", 1e-8);
            testCase.verifyFalse(valid);
        end

        function rollingMomentCancelsOverTheVehicle(testCase)
            % 5 m/s forward: M_roll = -s k_roll omega v_perp. CCW -3.847e-3 N m about x (rolls left), CW the opposite.
            entries = rotor_params();
            entries.p_propulsion.level.propeller = propulsion.PropellerModel.gzFull;
            total = zeros(3, 1);
            for i = 1:4
                M = propulsion.rollingMoment(769.4, [5; 0; 0], entries.p_rotor(i).spin_dir, 1e-6);
                testCase.verifyEqual(M, -entries.p_rotor(i).spin_dir * [3.847e-3; 0; 0], "AbsTol", 1e-15);
                total = total + M;
            end
            testCase.verifyEqual(total, zeros(3, 1), "AbsTol", 1e-15);
            % L1 has no spin sign: the four moments add to -4 k_roll omega v_perp.
            env = struct("air_density_kg_m3", 1.225, "air_velocity_frd_m_s", [5; 0; 0], "body_rates_frd_rad_s", zeros(3, 1), ...
                "height_agl_m", 10, "down_axis_frd", [0; 0; 1]);
            s = propulsion.rotorArrayStepInit(entries.p_rotor, 769.4);
            w = propulsion.rotorArrayStep(769.4 * ones(16, 1), s, env, struct("bus_voltage_v", 14.8), ...
                entries.p_rotor, entries.p_propulsion, 0.00025);
            testCase.verifyEqual(sum(w.moment_frd_nm(1:2, 1:4), 2), [-4 * 3.847e-3; 0], "AbsTol", 1e-12);
            % Every component counts.
            testCase.verifyEqual(propulsion.rollingMoment(1000, [3; -4; 2], 1, 1e-6), [-3e-3; 4e-3; -2e-3], "AbsTol", 1e-15);
        end
    end

    methods (Static)
        function b = blade(sigma)
            b = propulsion.bemtCalibration(8.54858e-6, 0.016 * 8.54858e-6, 1.225, 0.1397, sigma, 5.7, 1.15);
        end
    end
end
