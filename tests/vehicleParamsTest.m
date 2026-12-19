classdef vehicleParamsTest < matlab.unittest.TestCase
    % X500 vehicle parameters (issues #37, #48): config/vehicle/rigid_body_params.m and motor_params.m,
    % config/alloc/allocation_params.m, config/ctrl/px4_default_gains.m, config/profiles/*.m and
    % plant.staticMotorThrust.
    %
    % Source numbers: PX4-gazebo-models bb0b9cf9 models/x500_base/model.sdf and models/x500/model.sdf,
    % PX4-Autopilot tag v1.18.0 (935addf1) airframe 4001_gz_x500 and the parameter YAML files. The expected
    % values below are typed here from the SDF and combined with the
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
            testCase.applyFixture(matlab.unittest.fixtures.PathFixture(fullfile(root, "config", "alloc")));
            testCase.applyFixture(matlab.unittest.fixtures.PathFixture(fullfile(root, "config", "profiles")));
            testCase.applyFixture(matlab.unittest.fixtures.PathFixture(fullfile(root, "tests")));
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
            % v1.18.0 parameter YAML defaults, typed here. Fields are the PX4 names (D27), units are PX4's.
            g = px4_default_gains().px4_default_gains;
            expected = struct( ...
                "MC_ROLLRATE_P", 0.15, "MC_ROLLRATE_I", 0.2, "MC_ROLLRATE_D", 0.003, "MC_ROLLRATE_FF", 0, "MC_ROLLRATE_K", 1, "MC_RR_INT_LIM", 0.3, ...
                "MC_PITCHRATE_P", 0.15, "MC_PITCHRATE_I", 0.2, "MC_PITCHRATE_D", 0.003, "MC_PITCHRATE_FF", 0, "MC_PITCHRATE_K", 1, "MC_PR_INT_LIM", 0.3, ...
                "MC_YAWRATE_P", 0.2, "MC_YAWRATE_I", 0.1, "MC_YAWRATE_D", 0, "MC_YAWRATE_FF", 0, "MC_YAWRATE_K", 1, "MC_YR_INT_LIM", 0.3, ...
                "MC_YAW_TQ_CUTOFF", 2, ...
                "MC_ROLL_P", 4, "MC_PITCH_P", 4, "MC_YAW_P", 2.8, "MC_YAW_WEIGHT", 0.4, ...
                "MC_ROLLRATE_MAX", 220, "MC_PITCHRATE_MAX", 220, "MC_YAWRATE_MAX", 200, ...
                "MC_REF_W_N", 50, "MC_REF_FF", 0, "MC_REF_FF_MAX", 100, ...
                "MPC_XY_P", 0.95, "MPC_Z_P", 1, ...
                "MPC_XY_VEL_P_ACC", 1.8, "MPC_XY_VEL_I_ACC", 0.4, "MPC_XY_VEL_D_ACC", 0.2, ...
                "MPC_Z_VEL_P_ACC", 4, "MPC_Z_VEL_I_ACC", 2, "MPC_Z_VEL_D_ACC", 0, ...
                "MPC_XY_VEL_MAX", 12, "MPC_Z_VEL_MAX_UP", 3, "MPC_Z_VEL_MAX_DN", 1.5, ...
                "MPC_TILTMAX_AIR", 45, "MPC_TILTMAX_LND", 12, "MPC_THR_MIN", 0.12, "MPC_THR_MAX", 1, ...
                "MPC_THR_XY_MARG", 0.3, "MPC_VELD_LP", 5, ...
                "MPC_TKO_RAMP_T", 3, "MPC_TKO_SPEED", 1.5, "MPC_LAND_SPEED", 0.7, ...
                "LNDMC_Z_VEL_MAX", 0.25, "LNDMC_XY_VEL_MAX", 1.5, "LNDMC_ROT_MAX", 20, ...
                "COM_SPOOLUP_TIME", 1, "COM_DISARM_LAND", 2, ...
                "IMU_GYRO_CUTOFF", 40, "IMU_DGYRO_CUTOFF", 20);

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

        function motorParamsMatchGzSdf(testCase)
            % x500 model.sdf (bb0b9cf9): timeConstantUp 0.0125, timeConstantDown 0.025 for the four motors;
            % airframe 4001_gz_x500: SIM_GZ_EC_MIN1..4 150, SIM_GZ_EC_MAX1..4 1000; gz_bridge module.yaml: DIS default 0.
            m = motor_params().motor_params;
            r = rigid_body_params().rigid_body_params;

            testCase.verifyEqual(m, struct("time_constant_up_s", 0.0125, "time_constant_down_s", 0.025, ...
                "SIM_GZ_EC_MIN", 150, "SIM_GZ_EC_MAX", 1000, "SIM_GZ_EC_DIS", 0));
            testCase.verifyEqual(r.motor_speed_min_rad_s, m.SIM_GZ_EC_MIN, "the thrust map and the output range agree");
            testCase.verifyEqual(r.motor_speed_max_rad_s, m.SIM_GZ_EC_MAX);
        end

        function allocationParamsMatchAirframe(testCase)
            % Airframe 4001_gz_x500 (v1.18.0), typed: rotor 0..3 = front right, rear left, front left, rear right.
            sitl = px4test.effectiveParams("px4_v1_18_sitl");
            px = [0.13 -0.13 0.13 -0.13]; py = [0.22 -0.2 -0.22 0.2]; km = [0.05 0.05 -0.05 -0.05];
            for n = 0:3
                testCase.verifyEqual(sitl.(sprintf("CA_ROTOR%d_PX", n)), px(n + 1), "sitl PX " + n);
                testCase.verifyEqual(sitl.(sprintf("CA_ROTOR%d_PY", n)), py(n + 1), "sitl PY " + n);
                testCase.verifyEqual(sitl.(sprintf("CA_ROTOR%d_KM", n)), km(n + 1), "sitl KM " + n);
            end
            % The corrected profile is the plant geometry: PX4 position = FRD x and y, KM = spin sign * momentConstant.
            r = rigid_body_params().rigid_body_params;
            fixed = px4test.effectiveParams("x500_corrected");
            for n = 0:3
                testCase.verifyEqual(fixed.(sprintf("CA_ROTOR%d_PX", n)), r.motor_pos_frd_m(1, n + 1), "corrected PX " + n);
                testCase.verifyEqual(fixed.(sprintf("CA_ROTOR%d_PY", n)), r.motor_pos_frd_m(2, n + 1), "corrected PY " + n);
                testCase.verifyEqual(fixed.(sprintf("CA_ROTOR%d_KM", n)), r.motor_spin_dir(n + 1) * r.yaw_torque_per_thrust_m, "corrected KM " + n);
                testCase.verifyEqual(fixed.(sprintf("CA_ROTOR%d_PZ", n)), 0);
                testCase.verifyEqual(fixed.(sprintf("CA_ROTOR%d_CT", n)), 6.5);
            end
        end

        function hoverThrottleIsDerivedFromStaticMap(testCase)
            % Hover command from the plant map: thrust per motor = weight / 4, inverse of T = kF (w0 + c (w1 - w0))^2.
            p = rigid_body_params().rigid_body_params;
            thrust = p.mass_kg * p.gravity_m_s2 / 4;
            speed = sqrt(thrust / p.motor_thrust_coeff_n_s2);
            command = (speed - p.motor_speed_min_rad_s) / (p.motor_speed_max_rad_s - p.motor_speed_min_rad_s);

            testCase.verifyEqual(command, 0.7287, "AbsTol", 1e-4);
            testCase.verifyEqual(plant.staticMotorThrust(command * ones(4, 1), p), thrust * ones(4, 1), "RelTol", 1e-12, ...
                "the map returns weight / 4 at that command");
        end

        function everyPx4SourceCitesV118(testCase)
            % The first #37 citations named PX4 commit 35836139; every PX4 number is now checked against tag v1.18.0.
            root = fileparts(fileparts(mfilename("fullpath")));
            files = dir(fullfile(root, "config", "**", "*.m"));
            for k = 1:numel(files)
                text = fileread(fullfile(files(k).folder, files(k).name));
                testCase.verifyFalse(contains(text, "35836139"), files(k).name + " cites the old PX4 commit");
            end
            for file = ["ctrl/px4_default_gains.m", "alloc/allocation_params.m", "vehicle/motor_params.m", ...
                    "vehicle/rigid_body_params.m", "profiles/px4_v1_18_sitl.m", "profiles/x500_corrected.m", "px4/px4_param_manifest.m"]
                testCase.verifySubstring(fileread(fullfile(root, "config", file)), "v1.18.0", file + " names the PX4 tag");
            end
            for file = ["vehicle/motor_params.m", "vehicle/rigid_body_params.m", "profiles/x500_corrected.m"]
                testCase.verifySubstring(fileread(fullfile(root, "config", file)), "bb0b9cf9", file + " names the SDF commit");
            end
        end

        function profilesDifferOnlyInAllocAndThrust(testCase)
            % The profile files hold exactly the 14 profile parameters (no plant or other field), all of which differ;
            % merged with the shared config the two effective sets then differ in these names only.
            rawSitl = px4_v1_18_sitl().px4_v1_18_sitl;
            rawFixed = x500_corrected().x500_corrected;
            expected = ["THR_MDL_FAC"; "MPC_THR_HOVER"];
            for n = 0:3
                expected = [expected; compose("CA_ROTOR%d_" + ["PX"; "PY"; "KM"], n)]; %#ok<AGROW>
            end
            testCase.verifyEqual(sort(string(fieldnames(rawSitl))), sort(expected), "sitl profile fields");
            testCase.verifyEqual(sort(string(fieldnames(rawFixed))), sort(expected), "corrected profile fields");
            for name = expected'
                testCase.verifyNotEqual(rawSitl.(name), rawFixed.(name), name + " differs between the profiles");
            end

            sitl = px4test.effectiveParams("px4_v1_18_sitl");
            fixed = px4test.effectiveParams("x500_corrected");
            names = string(fieldnames(sitl));
            testCase.verifyEqual(sort(names), sort(string(fieldnames(fixed))), "same parameter names in both profiles");
            differing = names(arrayfun(@(n) ~isequal(sitl.(n), fixed.(n)), names));
            testCase.verifyEqual(sort(differing), sort(expected));
            testCase.verifyEqual([sitl.THR_MDL_FAC sitl.MPC_THR_HOVER fixed.THR_MDL_FAC fixed.MPC_THR_HOVER], [0 0.6 0.67 0.59]);
        end
    end
end
