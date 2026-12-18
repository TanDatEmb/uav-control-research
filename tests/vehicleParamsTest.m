classdef vehicleParamsTest < matlab.unittest.TestCase
    % X500 vehicle parameters (issue #37): config/vehicle/rigid_body_params.m, config/ctrl/px4_default_gains.m
    % and plant.staticMotorThrust.
    %
    % Source numbers: PX4-gazebo-models models/x500_base/model.sdf and models/x500/model.sdf (blob b7d0b7b3,
    % repository commit e5997f45), PX4-Autopilot airframe 4001_gz_x500 (dae7ea21) and the parameter YAML files
    % (commit 35836139). The expected values below are typed here from the SDF and combined with the
    % parallel-axis theorem written out in the test; they are not read from the config under test.
    %
    % Tolerances: sums of a handful of products, 16 eps relative. The thrust map is one multiply-add and a square.

    properties (Constant)
        Tight = 16 * eps;
        RotorMass = 0.016076923076923075;   % kg, rotor_0..3 links
        BaseMass = 2.0;                     % kg, base_link
        Arm = 0.174;                        % m, |x| = |y| of every rotor
        RotorZ = 0.06;                      % m, rotor above the base_link origin
    end

    methods (TestClassSetup)
        function addFolders(testCase)
            root = fileparts(fileparts(mfilename("fullpath")));
            testCase.applyFixture(matlab.unittest.fixtures.PathFixture(fullfile(root, "src")));
            testCase.applyFixture(matlab.unittest.fixtures.PathFixture(fullfile(root, "config", "vehicle")));
            testCase.applyFixture(matlab.unittest.fixtures.PathFixture(fullfile(root, "config", "ctrl")));
        end
    end

    methods (Test)
        function rigidBodyFieldsMatchTheSchema(testCase)
            p = rigid_body_params().rigid_body_params;

            testCase.verifyEqual(sort(string(fieldnames(p))), sort([ ...
                "mass_kg"; "inertia_kg_m2"; "gravity_m_s2"; "motor_pos_frd_m"; "motor_spin_dir"; ...
                "yaw_torque_per_thrust_m"; "motor_thrust_coeff_n_s2"; "motor_speed_min_rad_s"; ...
                "motor_speed_max_rad_s"; "motor_thrust_max_n"]));
        end

        function massIsTheBaseLinkPlusFourRotors(testCase)
            p = rigid_body_params().rigid_body_params;

            testCase.verifyEqual(p.mass_kg, vehicleParamsTest.BaseMass + 4 * vehicleParamsTest.RotorMass, "RelTol", testCase.Tight);
            testCase.verifyEqual(p.mass_kg, 2.0643076923076922, "RelTol", 1e-15, "typed value of 2 + 4 * 0.016076923...");
            testCase.verifyEqual(p.gravity_m_s2, 9.80665);
        end

        function inertiaIsTheBaseLinkPlusRotorsBySteinerAndOwnInertia(testCase)
            % About the base_link origin; the 1.9 mm shift of the centre of mass by the rotors changes Ixx by
            % m d^2 = 7e-6 kg m^2 (3e-4 relative) and is neglected (stated in the config).
            p = rigid_body_params().rigid_body_params;
            m = vehicleParamsTest.RotorMass;
            a2 = vehicleParamsTest.Arm^2;
            z2 = vehicleParamsTest.RotorZ^2;
            % A spinning propeller has no blade direction: mean of the two transverse rotor inertias, so Ixx = Iyy.
            transverse = (3.8464910483993325e-07 + 2.6115851691700804e-05) / 2;
            ixx = 0.02166666666666667 + 4 * (transverse + m * (a2 + z2));
            iyy = ixx;
            izz = 0.04000000000000001 + 4 * (2.649858234714004e-05 + m * (2 * a2));

            testCase.verifyEqual(diag(p.inertia_kg_m2), [ixx; iyy; izz], "RelTol", testCase.Tight);
            testCase.verifyEqual(p.inertia_kg_m2 - diag(diag(p.inertia_kg_m2)), zeros(3), "AbsTol", 0, ...
                "products of inertia cancel by the four-fold symmetry");
            testCase.verifyEqual(diag(p.inertia_kg_m2)', [0.0239, 0.0239, 0.0440], "AbsTol", 1e-4, "magnitudes");
        end

        function motorPositionsFollowThePx4RotorOrder(testCase)
            % PX4 CA_ROTOR0..3_PX/PY (FRD, x forward, y right): (+, +), (-, -), (+, -), (-, +) = ADR-0002 D18
            % (1 front-right, 2 rear-left, 3 front-left, 4 rear-right). z is up from the origin: -0.06 in FRD.
            p = rigid_body_params().rigid_body_params;
            a = vehicleParamsTest.Arm;
            ca = [a -a a -a; a -a -a a];

            testCase.verifyEqual(p.motor_pos_frd_m, [ca; -vehicleParamsTest.RotorZ * ones(1, 4)]);
            testCase.verifyEqual(p.motor_spin_dir, [1 1 -1 -1], "CA_ROTORn_KM = +0.05, +0.05, -0.05, -0.05");
        end

        function yawAndThrustCoefficientsAreTheGazeboMotorModel(testCase)
            % momentConstant 0.016, motorConstant 8.54858e-06, maxRotVelocity 1000; PX4 sim output range 150..1000.
            p = rigid_body_params().rigid_body_params;

            testCase.verifyEqual(p.yaw_torque_per_thrust_m, 0.016);
            testCase.verifyEqual(p.motor_thrust_coeff_n_s2, 8.54858e-06);
            testCase.verifyEqual(p.motor_speed_min_rad_s, 150);
            testCase.verifyEqual(p.motor_speed_max_rad_s, 1000);
            testCase.verifyEqual(p.motor_thrust_max_n, 8.54858e-06 * 1000^2, "RelTol", testCase.Tight);
        end

        function thrustToWeightRatioIsAboutOnePointSeven(testCase)
            p = rigid_body_params().rigid_body_params;

            ratio = 4 * p.motor_thrust_max_n / (p.mass_kg * p.gravity_m_s2);

            testCase.verifyEqual(ratio, 4 * 8.54858 / (2.0643076923076922 * 9.80665), "RelTol", 1e-14);
            testCase.verifyEqual(ratio, 1.69, "AbsTol", 0.01, "x500 hovers at about 59 % of its maximum thrust");
        end

        function staticThrustMapMatchesHandValues(testCase)
            % omega = 150 + cmd * 850 rad/s, T = kF omega^2.
            p = rigid_body_params().rigid_body_params;
            kF = 8.54858e-06;

            T = plant.staticMotorThrust([0; 0.5; 1; 0.25], p);

            testCase.verifyEqual(T, kF * [150; 575; 1000; 362.5].^2, "RelTol", testCase.Tight);
            testCase.verifyEqual(T(1), 0.1923430500000000, "RelTol", 1e-12, "idle thrust of the PX4 gz range");
            testCase.verifyEqual(T(3), 8.54858, "RelTol", testCase.Tight);
        end

        function staticThrustMapIsMonotoneAndKeepsTheShape(testCase)
            p = rigid_body_params().rigid_body_params;
            cmd = linspace(0, 1, 11);

            T = plant.staticMotorThrust(cmd, p);

            testCase.verifyEqual(size(T), size(cmd));
            testCase.verifyGreaterThan(diff(T), 0);
            testCase.verifyEqual(plant.staticMotorThrust(cmd', p), T');
        end

        function staticThrustMapRejectsBadInput(testCase)
            p = rigid_body_params().rigid_body_params;

            testCase.verifyError(@() plant.staticMotorThrust(1.0001, p), "plant:range");
            testCase.verifyError(@() plant.staticMotorThrust(-eps, p), "plant:range");
            testCase.verifyError(@() plant.staticMotorThrust(NaN, p), "plant:nonfinite");
            testCase.verifyError(@() plant.staticMotorThrust("0.5", p), "plant:type");
            testCase.verifyError(@() plant.staticMotorThrust(0.5, rmfield(p, "motor_thrust_coeff_n_s2")), "plant:params");
            q = p;
            q.motor_speed_min_rad_s = 2000;   % min above max
            testCase.verifyError(@() plant.staticMotorThrust(0.5, q), "plant:params");
        end

        function staticThrustMapFeedsQuadXWrench(testCase)
            % Hover command: 4 T = m g gives cmd = (sqrt(m g / (4 kF)) - 150) / 850 = 0.7287.
            p = rigid_body_params().rigid_body_params;
            cmd = (sqrt(p.mass_kg * p.gravity_m_s2 / (4 * p.motor_thrust_coeff_n_s2)) - 150) / 850;

            [force, torque] = plant.quadXWrench(plant.staticMotorThrust(cmd * ones(4, 1), p), p);

            testCase.verifyEqual(cmd, 0.7287, "AbsTol", 1e-4);
            testCase.verifyEqual(force, [0; 0; -p.mass_kg * p.gravity_m_s2], "RelTol", 1e-12);
            testCase.verifyEqual(torque, zeros(3, 1), "AbsTol", 1e-12);
        end

        function px4DefaultGainsAreThePublishedValues(testCase)
            g = px4_default_gains().px4_default_gains;
            expected = struct( ...
                "mc_rollrate_p", 0.15, "mc_rollrate_i", 0.2, "mc_rollrate_d", 0.003, "mc_rollrate_ff", 0, "mc_rollrate_k", 1, "mc_rr_int_lim", 0.3, ...
                "mc_pitchrate_p", 0.15, "mc_pitchrate_i", 0.2, "mc_pitchrate_d", 0.003, "mc_pitchrate_ff", 0, "mc_pitchrate_k", 1, "mc_pr_int_lim", 0.3, ...
                "mc_yawrate_p", 0.2, "mc_yawrate_i", 0.1, "mc_yawrate_d", 0, "mc_yawrate_ff", 0, "mc_yawrate_k", 1, "mc_yr_int_lim", 0.3, ...
                "mc_roll_p", 4, "mc_pitch_p", 4, "mc_yaw_p", 2.8, "mc_yaw_weight", 0.4, ...
                "mc_rollrate_max", 220, "mc_pitchrate_max", 220, "mc_yawrate_max", 200, ...
                "mpc_xy_p", 0.95, "mpc_z_p", 1, ...
                "mpc_xy_vel_p_acc", 1.8, "mpc_xy_vel_i_acc", 0.4, "mpc_xy_vel_d_acc", 0.2, ...
                "mpc_z_vel_p_acc", 4, "mpc_z_vel_i_acc", 2, "mpc_z_vel_d_acc", 0, ...
                "mpc_xy_vel_max", 12, "mpc_z_vel_max_up", 3, "mpc_z_vel_max_dn", 1.5, ...
                "mpc_tiltmax_air", 45, "mpc_tiltmax_lnd", 12, "mpc_thr_min", 0.12, "mpc_thr_max", 1, ...
                "imu_gyro_cutoff", 40, "imu_dgyro_cutoff", 20, "ca_rotor_km", 0.05);

            testCase.verifyEqual(g, expected);
        end

        function allGainsAreFiniteRealScalars(testCase)
            g = px4_default_gains().px4_default_gains;
            names = fieldnames(g);

            for k = 1:numel(names)
                v = g.(names{k});
                testCase.verifyTrue(isa(v, "double") && isreal(v) && isscalar(v) && isfinite(v) && v >= 0, names{k});
            end
        end
    end
end
