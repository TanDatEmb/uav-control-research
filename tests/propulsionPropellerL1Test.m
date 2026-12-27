classdef propulsionPropellerL1Test < matlab.unittest.TestCase
    % Propeller L1 gzFull (issue #59, ADR-0005 D36, docs/PLANT_ARCHITECTURE.md 7.2): rotor drag and rolling moment as in
    % gz-sim MulticopterMotorModel::UpdateForcesAndMoments (gz-sim8, gz-sim9 and gz-sim10 agree on the force code):
    %   H = -k_H omega v_perp, M_roll = -k_roll omega v_perp (no spin sign), v_perp = v - (v . a) a,
    %   v = air velocity at the hub = air_velocity + body_rates x r.
    % Constants typed here from PX4-gazebo-models bb0b9cf9 models/x500/model.sdf, not read from config:
    % rotorDragCoefficient 8.06428e-05, rollingMomentCoefficient 1e-06, motorConstant 8.54858e-06, momentConstant 0.016.

    properties (Constant)
        Dt = 0.00025;
        Lambda = 8.06428e-5;   % N s^2/(rad m)
        Mu = 1e-6;             % N m s^2/(rad m)
        KF = 8.54858e-6;       % N s^2/rad^2
        KQ = 0.016 * 8.54858e-6;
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
        function paramsHoldTheGzValuesAndDefaultToL0(testCase)
            pp = rotor_params().p_propulsion;
            testCase.verifyEqual(pp.rotor_drag_coeff_n_s2_m, testCase.Lambda);
            testCase.verifyEqual(pp.rolling_moment_coeff_nm_s2_m, testCase.Mu);
            testCase.verifyEqual(pp.level.propeller, propulsion.PropellerModel.gzHover, "L0 stays the default level");
            testCase.verifyEqual(int32(propulsion.PropellerModel.gzFull), int32(1));
        end

        function gzHoverIgnoresTheAirVelocity(testCase)
            % L0 unchanged: thrust and reaction torque only, whatever the air velocity and the body rates.
            [pr, pp] = propulsionPropellerL1Test.params("gzHover");
            omega = [600; 700; 800; 900];
            [w0, t0] = propulsionPropellerL1Test.oneStep(omega, [0; 0; 0], [0; 0; 0], pr, pp);
            [w, t] = propulsionPropellerL1Test.oneStep(omega, [5; -4; 3], [1; -2; 3], pr, pp);
            testCase.verifyTrue(isequaln(w, w0) && isequaln(t, t0));
            old = rmfield(pp, ["rotor_drag_coeff_n_s2_m", "rolling_moment_coeff_nm_s2_m"]);   % L0 does not need the L1 values
            testCase.verifyTrue(isequaln(propulsionPropellerL1Test.oneStep(omega, [5; -4; 3], [1; -2; 3], pr, old), w0));
            testCase.verifyEqual(w.force_frd_n(:, 1:4), [zeros(2, 4); -testCase.KF * omega'.^2], "AbsTol", 1e-12);
            testCase.verifyEqual(w.moment_frd_nm(:, 1:4), [zeros(2, 4); testCase.KQ * omega'.^2 .* [1 1 -1 -1]], "AbsTol", 1e-12);
        end

        function atZeroAirVelocityEqualsL0(testCase)
            % 2000 steps with changing commands: wrench, telemetry and state equal L0.
            [pr, p0] = propulsionPropellerL1Test.params("gzHover");
            [~, p1] = propulsionPropellerL1Test.params("gzFull");
            env = propulsionPropellerL1Test.env([0; 0; 0], [0; 0; 0]);
            power = struct("bus_voltage_v", 14.8);
            s0 = propulsion.rotorArrayStepInit(pr, [150; 1000; 500; 769.4]);
            s1 = s0;
            worst = 0;
            for k = 1:2000
                ref = [500 + 700 * sin(0.01 * k + [0; 1.5; 3; 4.5]); zeros(12, 1)];
                [w0, t0, s0] = propulsion.rotorArrayStep(ref, s0, env, power, pr, p0, testCase.Dt);
                [w1, t1, s1] = propulsion.rotorArrayStep(ref, s1, env, power, pr, p1, testCase.Dt);
                dF = abs(w1.force_frd_n(:, 1:4) - w0.force_frd_n(:, 1:4));
                dM = abs(w1.moment_frd_nm(:, 1:4) - w0.moment_frd_nm(:, 1:4));
                worst = max([worst; dF(:); dM(:)]);
                testCase.assertTrue(isequaln(t1, t0) && isequal(s1, s0), "telemetry and state equal L0");
            end
            testCase.verifyLessThanOrEqual(worst, 1e-12);
        end

        function handCaseForwardFlight(testCase)
            % omega 769.4 rad/s, 5 m/s forward: H = -8.06428e-5 * 769.4 * 5 = -0.31023 N along x on every rotor and
            % M_roll = -1e-6 * 769.4 * 5 = -3.847e-3 N m about x, same sign for CCW and CW rotors (gz has no spin sign).
            [pr, pp] = propulsionPropellerL1Test.params("gzFull");
            [w, tel] = propulsionPropellerL1Test.oneStep(769.4 * ones(4, 1), [5; 0; 0], [0; 0; 0], pr, pp);
            T = testCase.KF * 769.4^2;
            testCase.verifyEqual(w.force_frd_n(1, 1:4), -0.3102 * ones(1, 4), "AbsTol", 5e-5, "issue #59 value");
            testCase.verifyEqual(w.force_frd_n(:, 1:4), repmat([-0.31023285160; 0; -T], 1, 4), "AbsTol", 1e-10);
            testCase.verifyEqual(w.moment_frd_nm(:, 1:4), ...
                [-3.847e-3 * ones(1, 4); zeros(1, 4); testCase.KQ * 769.4^2 * [1 1 -1 -1]], "AbsTol", 1e-12);
            testCase.verifyEqual(tel.rotor_thrust_n(1:4), T * ones(4, 1), "AbsTol", 1e-12, "thrust is along the axis only");
            testCase.verifyEqual(tel.propeller_model_valid(1:4), true(4, 1));

            % At the origin: 4 H along x; the hubs are 0.06 m above it, so drag pitches the nose up by 4 * 0.06 * 0.31023;
            % the rolling moments add up; the yaw parts cancel between left and right.
            zw = struct("force_frd_n", zeros(3, 1), "torque_frd_nm", zeros(3, 1));
            [force, torque] = plant.wrenchSum(w, pr, zw, zw);
            testCase.verifyEqual(force, [-1.2409314064; 0; -4 * T], "AbsTol", 1e-9);
            testCase.verifyEqual(torque, [-0.015388; 0.074455884384; 0], "AbsTol", 1e-9);
        end

        function sidewardFlightDragsAlongY(testCase)
            % 2 m/s to the right at 1000 rad/s: H = -0.1612856 N along y, M_roll = -2e-3 N m about y.
            [pr, pp] = propulsionPropellerL1Test.params("gzFull");
            [w, ~] = propulsionPropellerL1Test.oneStep(1000 * ones(4, 1), [0; 2; 0], [0; 0; 0], pr, pp);
            testCase.verifyEqual(w.force_frd_n(1:2, 1:4), repmat([0; -0.1612856], 1, 4), "AbsTol", 1e-12);
            testCase.verifyEqual(w.moment_frd_nm(1:2, 1:4), repmat([0; -2e-3], 1, 4), "AbsTol", 1e-12);
        end

        function axialVelocityGivesNoDrag(testCase)
            % Climb and descent along the thrust axis, upright and with a tilted axis (0.6, 0, -0.8).
            [pr, p0] = propulsionPropellerL1Test.params("gzHover");
            [~, p1] = propulsionPropellerL1Test.params("gzFull");
            omega = [600; 700; 800; 900];
            for a = [[0; 0; -1], [0.6; 0; -0.8]]
                for i = 1:4
                    pr(i).axis_frd = a;
                end
                for climb = [-3, 4]
                    [w0, ~] = propulsionPropellerL1Test.oneStep(omega, climb * a, [0; 0; 0], pr, p0);
                    [w1, ~] = propulsionPropellerL1Test.oneStep(omega, climb * a, [0; 0; 0], pr, p1);
                    testCase.verifyEqual(w1.force_frd_n(:, 1:4), w0.force_frd_n(:, 1:4), "AbsTol", 1e-12);
                    testCase.verifyEqual(w1.moment_frd_nm(:, 1:4), w0.moment_frd_nm(:, 1:4), "AbsTol", 1e-12);
                end
            end
        end

        function onlyTheInPlaneVelocityDrags(testCase)
            % a = (0.6, 0, -0.8), v = (5, 0, 0): V_c = 3, v_perp = (5, 0, 0) - 3 a = (3.2, 0, 2.4), 4 m/s.
            [pr, pp] = propulsionPropellerL1Test.params("gzFull");
            a = [0.6; 0; -0.8];
            for i = 1:4
                pr(i).axis_frd = a;
            end
            [w, tel] = propulsionPropellerL1Test.oneStep(1000 * ones(4, 1), [5; 0; 0], [0; 0; 0], pr, pp);
            drag = w.force_frd_n(:, 1:4) - a * tel.rotor_thrust_n(1:4)';
            testCase.verifyEqual(drag, repmat(-0.0806428 * [3.2; 0; 2.4], 1, 4), "AbsTol", 1e-12);
            roll = w.moment_frd_nm(:, 1:4) + a * (testCase.KQ * 1e6 * [1 1 -1 -1]);
            testCase.verifyEqual(roll, repmat(-1e-3 * [3.2; 0; 2.4], 1, 4), "AbsTol", 1e-12);
        end

        function yawRateGivesTangentialDrag(testCase)
            % r = 2 rad/s, hubs at (+-0.174, +-0.174): v_i = Omega x r_i = (-2 y_i, 2 x_i, 0). Rotors in PX4 order: front
            % right, rear left, front left, rear right. No net force; the drag damps the yaw: -lambda omega 2 (x^2 + y^2) each.
            [pr, pp] = propulsionPropellerL1Test.params("gzFull");
            [w, ~] = propulsionPropellerL1Test.oneStep(769.4 * ones(4, 1), [0; 0; 0], [0; 0; 2], pr, pp);
            c = testCase.Lambda * 769.4 * 0.348;
            testCase.verifyEqual(w.force_frd_n(1:2, 1:4), c * [1 -1 -1 1; -1 1 -1 1], "AbsTol", 1e-12);
            testCase.verifyEqual(w.moment_frd_nm(1:2, 1:4), testCase.Mu * 769.4 * 0.348 * [1 -1 -1 1; -1 1 -1 1], "AbsTol", 1e-12);
            zw = struct("force_frd_n", zeros(3, 1), "torque_frd_nm", zeros(3, 1));
            [force, torque] = plant.wrenchSum(w, pr, zw, zw);
            testCase.verifyEqual(force(1:2), [0; 0], "AbsTol", 1e-12);
            testCase.verifyEqual(torque, [0; 0; -4 * testCase.Lambda * 769.4 * 2 * 2 * 0.174^2], "AbsTol", 1e-12);
        end

        function rollRateDragsThroughTheHubHeight(testCase)
            % p = 3 rad/s, hubs at z = -0.06: v_i = (0, 0.18, 3 y_i); only the 0.18 m/s in the rotor plane drags.
            [pr, pp] = propulsionPropellerL1Test.params("gzFull");
            [w, ~] = propulsionPropellerL1Test.oneStep(1000 * ones(4, 1), [0; 0; 0], [3; 0; 0], pr, pp);
            testCase.verifyEqual(w.force_frd_n(:, 1:4), repmat([0; -0.0806428 * 0.18; -testCase.KF * 1e6], 1, 4), "AbsTol", 1e-12);
            testCase.verifyEqual(w.moment_frd_nm(1:2, 1:4), repmat([0; -1e-3 * 0.18], 1, 4), "AbsTol", 1e-12);
        end

        function dragUsesTheUpdatedSpeed(testCase)
            % One step of 12.5 ms from 500 to 1000 rad/s: omega = 1000 - 500 exp(-1). gz uses the previous-step speed; that
            % lag is not copied (ADR-0005 D36). A rotor at rest has no drag.
            [pr, pp] = propulsionPropellerL1Test.params("gzFull");
            s = propulsion.rotorArrayStepInit(pr, [500; 500; 500; 0]);
            env = propulsionPropellerL1Test.env([5; 0; 0], [0; 0; 0]);
            [w, ~] = propulsion.rotorArrayStep([1000; 1000; 1000; zeros(13, 1)], s, env, struct("bus_voltage_v", 14.8), pr, pp, 0.0125);
            omega = 1000 - 500 * exp(-1);
            testCase.verifyEqual(w.force_frd_n(1, 1:4), -5 * testCase.Lambda * omega * [1 1 1 0], "AbsTol", 1e-12);
            testCase.verifyEqual(w.moment_frd_nm(1, 1:4), -5 * testCase.Mu * omega * [1 1 1 0], "AbsTol", 1e-12);
        end

        function scalesActOnThrustAndTorqueOnly(testCase)
            % docs/PLANT_ARCHITECTURE.md section 5: thrust_scale multiplies T only, torque_scale Q only.
            [pr, pp] = propulsionPropellerL1Test.params("gzFull");
            pr(3).thrust_scale = 0.8;
            pr(2).torque_scale = 0.5;
            [w, ~] = propulsionPropellerL1Test.oneStep(1000 * ones(4, 1), [5; 0; 0], [0; 0; 0], pr, pp);
            testCase.verifyEqual(w.force_frd_n(1, 1:4), -5 * 0.0806428 * ones(1, 4), "AbsTol", 1e-12);
            testCase.verifyEqual(w.moment_frd_nm(1, 1:4), -5e-3 * ones(1, 4), "AbsTol", 1e-12);
            testCase.verifyEqual(w.force_frd_n(3, 1:4), -testCase.KF * 1e6 * [1 1 0.8 1], "AbsTol", 1e-12);
            testCase.verifyEqual(w.moment_frd_nm(3, 1:4), testCase.KQ * 1e6 * [1 0.5 -1 -1], "AbsTol", 1e-12);
        end

        function windCarriesNoDragWhenMovingWithIt(testCase)
            % Yaw 90 deg (FRD x = east), 3 m/s east in 3 m/s east wind: no drag. The same speed in still air drags along -x,
            % and a hover in that wind is pushed along +x.
            [pr, pp] = propulsionPropellerL1Test.params("gzFull");
            q = [cos(pi / 4); 0; 0; sin(pi / 4)];
            east = [0; 3; 0];
            expected = 3 * 0.0806428 * [0, -1, 1];
            velocity = [east, east, zeros(3, 1)];
            wind = [east, zeros(3, 1), east];
            for k = 1:3
                env = plant.rotorEnvironment([0; 0; -1; velocity(:, k); q; zeros(3, 1)], wind(:, k), 1.225, 0);
                s = propulsion.rotorArrayStepInit(pr, 1000);
                w = propulsion.rotorArrayStep(1000 * ones(16, 1), s, env, struct("bus_voltage_v", 14.8), pr, pp, testCase.Dt);
                testCase.verifyEqual(w.force_frd_n(1:2, 1:4), repmat([expected(k); 0], 1, 4), "AbsTol", 1e-12);
            end
        end

        function randomCasesMatchTheGzFormula(testCase)
            % gz writes the force code in world (ENU) coordinates; here the same formula in body FLU (y and z flipped), with
            % a different unit axis per rotor. diag([1 -1 -1]) is FRD to FLU for force, moment, velocity and rate vectors.
            [pr, pp] = propulsionPropellerL1Test.params("gzFull");
            stream = RandStream("mt19937ar", "Seed", 59);
            flip = diag([1 -1 -1]);
            for k = 1:200
                for i = 1:4
                    a = randn(stream, 3, 1);
                    pr(i).axis_frd = a / sqrt(sum(a.^2));
                end
                omega = 1000 * rand(stream, 4, 1);
                v = 10 * randn(stream, 3, 1);
                rates = 3 * randn(stream, 3, 1);
                [w, ~] = propulsionPropellerL1Test.oneStep(omega, v, rates, pr, pp);
                for i = 1:4
                    axis = flip * pr(i).axis_frd;
                    r = flip * pr(i).position_frd_m;
                    W = flip * rates;
                    linkVelocity = flip * v + [0 -W(3) W(2); W(3) 0 -W(1); -W(2) W(1) 0] * r;
                    perpendicular = (eye(3) - axis * axis') * linkVelocity;
                    force = testCase.KF * omega(i)^2 * axis - omega(i) * testCase.Lambda * perpendicular;
                    moment = -pr(i).spin_dir * testCase.KQ * omega(i)^2 * axis - omega(i) * testCase.Mu * perpendicular;
                    testCase.verifyEqual(flip * w.force_frd_n(:, i), force, "AbsTol", 1e-12);
                    testCase.verifyEqual(flip * w.moment_frd_nm(:, i), moment, "AbsTol", 1e-12);
                end
            end
        end

        function aZeroCoefficientSwitchesOneEffectOff(testCase)
            [pr, pp] = propulsionPropellerL1Test.params("gzFull");
            noDrag = pp; noDrag.rotor_drag_coeff_n_s2_m = 0;
            noRoll = pp; noRoll.rolling_moment_coeff_nm_s2_m = 0;
            omega = 1000 * ones(4, 1);
            [w, ~] = propulsionPropellerL1Test.oneStep(omega, [5; 0; 0], [0; 0; 0], pr, noDrag);
            testCase.verifyEqual([w.force_frd_n(1, 1:4); w.moment_frd_nm(1, 1:4)], repmat([0; -5e-3], 1, 4), "AbsTol", 1e-12);
            [w, ~] = propulsionPropellerL1Test.oneStep(omega, [5; 0; 0], [0; 0; 0], pr, noRoll);
            testCase.verifyEqual([w.force_frd_n(1, 1:4); w.moment_frd_nm(1, 1:4)], repmat([-0.403214; 0], 1, 4), "AbsTol", 1e-12);
        end

        function unusedSlotsAreNaN(testCase)
            [pr, pp] = propulsionPropellerL1Test.params("gzFull");
            [w, tel] = propulsionPropellerL1Test.oneStep(500 * ones(4, 1), [5; 1; -2], [0.1; 0.2; 0.3], pr, pp);
            testCase.verifyTrue(all(isnan(w.force_frd_n(:, 5:12)), "all") && all(isnan(w.moment_frd_nm(:, 5:12)), "all"));
            testCase.verifyTrue(all(isfinite(w.force_frd_n(:, 1:4)), "all") && all(isfinite(w.moment_frd_nm(:, 1:4)), "all"));
            testCase.verifyTrue(all(isnan(tel.rotor_thrust_n(5:12))));
            testCase.verifyEqual(tel.propeller_model_valid, [true(4, 1); false(8, 1)]);
        end

        function badInputsAreRejected(testCase)
            [pr, pp] = propulsionPropellerL1Test.params("gzFull");
            step = @(env, pr, pp) propulsion.rotorArrayStep(zeros(16, 1), propulsion.rotorArrayStepInit(pr, 0), env, ...
                struct("bus_voltage_v", 14.8), pr, pp, 0.00025);
            env = propulsionPropellerL1Test.env([1; 2; 3], [0; 0; 0]);
            for f = ["rotor_drag_coeff_n_s2_m", "rolling_moment_coeff_nm_s2_m"]
                testCase.verifyError(@() step(env, pr, rmfield(pp, f)), "propulsion:params", f + " missing");
                for value = [-1, NaN, Inf]
                    bad = pp; bad.(f) = value;
                    testCase.verifyError(@() step(env, pr, bad), "propulsion:params", f);
                end
            end
            bad = pp; bad.level.propeller = propulsion.PropellerModel.empty;
            testCase.verifyError(@() step(env, pr, bad), "propulsion:params");
            bad = pp; bad.level.propeller = 1;   % the number, not the enum member
            testCase.verifyError(@() step(env, pr, bad), "propulsion:params");
            bad = pr; bad(2).axis_frd = [0; 0; -2];   % v_perp needs a unit axis
            testCase.verifyError(@() step(env, bad, pp), "propulsion:params");
            bad = pr; bad(4).position_frd_m = [0.1; NaN; 0];
            testCase.verifyError(@() step(env, bad, pp), "propulsion:params");
            for f = ["air_velocity_frd_m_s", "body_rates_frd_rad_s"]
                bad = env; bad.(f) = [0; NaN; 0];
                testCase.verifyError(@() step(bad, pr, pp), "propulsion:input", f);
            end
        end
    end

    methods (Static)
        function [pr, pp] = params(level)
            entries = rotor_params();
            pr = entries.p_rotor;
            pp = entries.p_propulsion;
            pp.level.propeller = propulsion.PropellerModel.(level);
        end

        function e = env(airVelocity, bodyRates)
            e = struct("air_density_kg_m3", 1.225, "air_velocity_frd_m_s", airVelocity, "body_rates_frd_rad_s", bodyRates, ...
                "height_agl_m", 10, "down_axis_frd", [0; 0; 1]);
        end

        function [w, tel] = oneStep(omega, airVelocity, bodyRates, pr, pp)
            % One step with the command equal to the state: the lag leaves the speed unchanged.
            s = propulsion.rotorArrayStepInit(pr, omega);
            [w, tel] = propulsion.rotorArrayStep([omega; zeros(12, 1)], s, propulsionPropellerL1Test.env(airVelocity, bodyRates), ...
                struct("bus_voltage_v", 14.8), pr, pp, propulsionPropellerL1Test.Dt);
        end
    end
end
