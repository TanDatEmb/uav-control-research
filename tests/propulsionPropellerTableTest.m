classdef propulsionPropellerTableTest < matlab.unittest.TestCase
    % Propeller from kT(J) and kP(J) tables (issue #155). Not wired into the rotor group yet.
    %   n = omega / (2 pi), J = V_c / (n D), T = kT rho n^2 D^4, P = kP rho n^3 D^5, Q = P / omega.
    % Constants typed here: D 0.2794 m, k_F 8.54858e-06 N s^2, k_Q = 0.016 k_F. The table is synthetic (real data: #137).

    properties (Constant)
        D = 0.2794;
        KF = 8.54858e-6;
        KQ = 0.016 * 8.54858e-6;
        J = [0; 0.2; 0.5; 0.8];
        KT = [0.10; 0.09; 0.06; 0.01];
        KP = [0.040; 0.042; 0.036; 0.016];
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
        function constantTablesGiveL0AtHover(testCase)
            % kT = k_F (2 pi)^2 / (rho D^4), kP = 2 pi k_Q (2 pi)^2 / (rho D^5) at rho 1.225: L0 of the rotor group.
            kT = testCase.KF * (2 * pi)^2 / (1.225 * testCase.D^4);
            kP = 2 * pi * testCase.KQ * (2 * pi)^2 / (1.225 * testCase.D^5);
            entries = rotor_params();
            testCase.assertEqual(entries.p_rotor(1).spin_dir, 1);
            env = struct("air_density_kg_m3", 1.225, "air_velocity_frd_m_s", zeros(3, 1), "body_rates_frd_rad_s", zeros(3, 1), ...
                "height_agl_m", 10, "down_axis_frd", [0; 0; 1]);
            for omega = [0, 0.5, 150, 769.4, 1000]
                s = propulsion.rotorArrayStepInit(entries.p_rotor, omega);
                w = propulsion.rotorArrayStep(omega * ones(16, 1), s, env, struct("bus_voltage_v", 14.8), ...
                    entries.p_rotor, entries.p_propulsion, 0.00025);
                ratio = propulsion.advanceRatio(0, omega, testCase.D);
                [t, p, valid] = propulsion.propellerCoefficients(ratio, testCase.J, kT * ones(4, 1), kP * ones(4, 1));
                [T, Q] = propulsion.propellerThrustTorque(t, p, 1.225, omega, testCase.D);
                testCase.verifyEqual([0; 0; -T], w.force_frd_n(:, 1), "AbsTol", 1e-12);
                testCase.verifyEqual([0; 0; Q], w.moment_frd_nm(:, 1), "AbsTol", 1e-12);
                testCase.verifyTrue(valid);
            end
        end

        function advanceRatioHandValues(testCase)
            % 100 rev/s, D 0.25 m: n D = 25 m/s, so 5 m/s climb is J = 0.2 and 5 m/s descent J = -0.2.
            omega = 200 * pi;
            testCase.verifyEqual(propulsion.advanceRatio(5, omega, 0.25), 0.2, "AbsTol", 1e-15);
            testCase.verifyEqual(propulsion.advanceRatio(-5, omega, 0.25), -0.2, "AbsTol", 1e-15);
            testCase.verifyEqual(propulsion.advanceRatio(5, 0, 0.25), 0, "a stopped rotor uses the static coefficients");
            testCase.verifyEqual(propulsion.advanceRatio(5, 0.999, 0.25), 0);
            testCase.verifyEqual(propulsion.advanceRatio(5, 1, 0.25), 5 / (0.25 / (2 * pi)), "RelTol", 1e-15);
        end

        function pointsBetweenRowsAreLinear(testCase)
            % Middle of row 1-2, a third into 2-3, three quarters into 3-4; and the rows themselves.
            ratio = [0.1, 0.3, 0.725, testCase.J'];
            kT = [0.095, 0.08, 0.0225, testCase.KT'];
            kP = [0.041, 0.040, 0.021, testCase.KP'];
            for k = 1:numel(ratio)
                [t, p, valid] = propulsion.propellerCoefficients(ratio(k), testCase.J, testCase.KT, testCase.KP);
                testCase.verifyEqual([t, p], [kT(k), kP(k)], "AbsTol", 1e-15);
                testCase.verifyTrue(valid);
            end
        end

        function outsideTheTableHoldsTheEndAndClearsTheFlag(testCase)
            last = numel(testCase.J);
            for ratio = [-5, -1e-9, 0.8 + 1e-9, 3]
                [t, p, valid] = propulsion.propellerCoefficients(ratio, testCase.J, testCase.KT, testCase.KP);
                row = 1 + (last - 1) * (ratio > 0);
                testCase.verifyEqual([t, p], [testCase.KT(row), testCase.KP(row)]);
                testCase.verifyFalse(valid);
            end
        end

        function smallestTableAndNegativeRows(testCase)
            % Two rows, from descent (J < 0) to climb.
            [t, p, valid] = propulsion.propellerCoefficients(0, [-0.5; 0.5], [0.2; 0.1], [0.06; 0.02]);
            testCase.verifyEqual([t, p], [0.15, 0.04], "AbsTol", 1e-15);
            testCase.verifyTrue(valid);
            % Constant tables give the constants exactly, or within rounding, also between the rows.
            [t, p] = propulsion.propellerCoefficients(0.1, [-0.5; 0.5], [0.1; 0.1], [0.04; 0.04]);
            testCase.verifyEqual([t, p], [0.1, 0.04], "AbsTol", 1e-15);
        end

        function aNaNIsNotHidden(testCase)
            [t, p, valid] = propulsion.propellerCoefficients(NaN, testCase.J, testCase.KT, testCase.KP);
            testCase.verifyTrue(isnan(t) && isnan(p) && ~valid);
        end

        function thrustAndTorqueHandValues(testCase)
            % rho 1.2, 100 rev/s, D 0.25 m, kT 0.1, kP 0.04: T = 0.1 * 1.2 * 1e4 * 0.25^4 = 4.6875 N;
            % P = 0.04 * 1.2 * 1e6 * 0.25^5 = 46.875 W, Q = P / (200 pi) = 0.0746039 N m.
            [T, Q] = propulsion.propellerThrustTorque(0.1, 0.04, 1.2, 200 * pi, 0.25);
            testCase.verifyEqual(T, 4.6875, "AbsTol", 1e-12);
            testCase.verifyEqual(Q, 46.875 / (200 * pi), "AbsTol", 1e-12);
            [T2, Q2] = propulsion.propellerThrustTorque(0.1, 0.04, 0.6, 200 * pi, 0.25);
            testCase.verifyEqual([T2, Q2], [T, Q] / 2, "AbsTol", 1e-12, "proportional to the density");
            [T0, Q0] = propulsion.propellerThrustTorque(0.1, 0.04, 1.2, 0, 0.25);
            testCase.verifyEqual([T0, Q0], [0, 0]);
        end
    end
end
