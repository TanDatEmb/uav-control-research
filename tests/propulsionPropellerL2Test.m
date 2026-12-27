classdef propulsionPropellerL2Test < matlab.unittest.TestCase
    % Propeller levels bemt and advanceRatioTable in the rotor group (issues #60 and #155, docs/PLANT_ARCHITECTURE.md 7.2):
    % propulsion.rotorArrayStep,
    % trim_hover and the blade data of config/vehicle/rotor_params.m. The bemt functions themselves:
    % tests/propulsionBemtTest.m; against the scalar reference: tests/propulsionStagesTest.m; in flight:
    % tests/modelVariantTest.m.

    properties (Constant)
        Hover = 769.4   % rad/s, close to the hover speed of the X500
    end

    properties (TestParameter)
        physical = {'bemt', 'advanceRatioTable'}   % what both levels share
    end

    methods (TestClassSetup)
        function addFolders(testCase)
            root = fileparts(fileparts(mfilename("fullpath")));
            for folder = ["src", "tools", "config/vehicle", "config/env"]
                testCase.applyFixture(matlab.unittest.fixtures.PathFixture(fullfile(root, folder)));
            end
        end
    end

    methods (Test)
        function bladeDataMatchTheDesign(testCase)
            % Table of 7.2 L2.
            [~, pp] = propulsionPropellerL2Test.params("bemt");
            testCase.verifyEqual(int32(propulsion.PropellerModel.bemt), int32(2));
            testCase.verifyEqual([pp.blade.radius_m, pp.blade.solidity, pp.blade.lift_slope_per_rad, ...
                pp.blade.induced_power_factor, pp.blade.reference_density_kg_m3], [0.1397, 0.0911, 5.7, 1.15, 1.225]);
            testCase.verifyEqual(pp.blade.pitch_75_rad, 0.1484, "AbsTol", 5e-5);
            testCase.verifyEqual(pp.blade.profile_drag_coeff, 0.02685, "AbsTol", 5e-6);   % the table cuts it to 0.0268
        end

        function tableOfTheConfigRepeatsBemtInAxialFlow(testCase)
            % C_T(0) = k_F (2 pi)^2 / (rho_0 D^4), C_P(0) = k_Q (2 pi)^3 / (rho_0 D^5), D = 0.2794 m. Between the rows the
            % linear interpolation stays within 0.2 % of the hover thrust.
            [pr, l2] = propulsionPropellerL2Test.params("bemt");
            [~, pp] = propulsionPropellerL2Test.params("advanceRatioTable");
            testCase.verifyEqual(int32(propulsion.PropellerModel.advanceRatioTable), int32(3));
            t = pp.advance_ratio_table;
            row = t.advance_ratio == 0;
            testCase.assertEqual(nnz(row), 1);
            testCase.verifyEqual([t.advance_ratio(1), t.advance_ratio(end), t.diameter_m], [-0.08, 0.3, 0.2794], "AbsTol", 1e-15);
            testCase.verifyEqual(t.thrust_coeff(row), 8.54858e-6 * (2 * pi)^2 / (1.225 * 0.2794^4), "RelTol", 1e-12);
            testCase.verifyEqual(t.power_coeff(row), 0.016 * 8.54858e-6 * (2 * pi)^3 / (1.225 * 0.2794^5), "RelTol", 1e-12);
            omega = propulsionPropellerL2Test.Hover;
            hover = propulsionPropellerL2Test.oneStep(omega, zeros(3, 1), 1.225, pr, l2);
            for climb = -2.5:0.7:9.5
                [a, telemetry] = propulsionPropellerL2Test.oneStep(omega, [0; 0; -climb], 1.1, pr, pp);
                testCase.verifyTrue(all(telemetry.propeller_model_valid(1:4)));
                b = propulsionPropellerL2Test.oneStep(omega, [0; 0; -climb], 1.1, pr, l2);
                testCase.verifyEqual(a.force_frd_n(3, 1:4), b.force_frd_n(3, 1:4), "AbsTol", 2e-3 * abs(hover.force_frd_n(3, 1)));
                testCase.verifyEqual(a.moment_frd_nm(3, 1:4), b.moment_frd_nm(3, 1:4), "AbsTol", 2e-3 * abs(hover.moment_frd_nm(3, 1)));
            end
        end

        function tableValuesReachTheWrench(testCase)
            % Synthetic table, D 0.25 m, 100 rev/s, climb 2.5 m/s: J 0.1, C_T 0.095, C_P 0.041, at 1.2 kg/m^3:
            % T = 4.453125 N, Q = 0.041 * 1.2 * 1e4 * 0.25^5 / (2 pi) = 0.0764690 N m.
            [pr, pp] = propulsionPropellerL2Test.params("advanceRatioTable");
            pp.advance_ratio_table = struct("advance_ratio", [0; 0.2; 0.5], "thrust_coeff", [0.10; 0.09; 0.06], ...
                "power_coeff", [0.040; 0.042; 0.036], "diameter_m", 0.25);
            [wrench, telemetry] = propulsionPropellerL2Test.oneStep(200 * pi, [0; 0; -2.5], 1.2, pr, pp);
            testCase.verifyEqual(wrench.force_frd_n(3, 1:4), -4.453125 * ones(1, 4), "RelTol", 1e-12);
            testCase.verifyEqual(wrench.moment_frd_nm(3, 1:4), 0.041 * 1.2 * 1e4 * 0.25^5 / (2 * pi) * [pr.spin_dir], "RelTol", 1e-12);
            testCase.verifyTrue(all(telemetry.propeller_model_valid(1:4)));
            inWind = propulsionPropellerL2Test.oneStep(200 * pi, [5; -3; -2.5], 1.2, pr, pp);
            testCase.verifyEqual(inWind.force_frd_n(3, 1:4), wrench.force_frd_n(3, 1:4), "RelTol", 1e-12, "no in-plane effect");
            testCase.verifyEqual(inWind.moment_frd_nm(3, 1:4), wrench.moment_frd_nm(3, 1:4), "RelTol", 1e-12);
            for outside = [0.1, -15; 0.10, 0.06]   % velocity down (J -0.004 and 0.6), C_T of the row that is held
                [held, telemetry] = propulsionPropellerL2Test.oneStep(200 * pi, [0; 0; outside(1)], 1.2, pr, pp);
                testCase.verifyFalse(any(telemetry.propeller_model_valid(1:4)), "outside this table");
                testCase.verifyEqual(held.force_frd_n(3, 1:4), -outside(2) * 46.875 * ones(1, 4), "RelTol", 1e-12);
            end
        end

        function constantTableEqualsL0AtHover(testCase)
            % Acceptance of #155: C_T and C_P from k_F and k_Q in every row.
            [pr, pp] = propulsionPropellerL2Test.params("advanceRatioTable");
            [~, l0] = propulsionPropellerL2Test.params("gzHover");
            pp.advance_ratio_table = struct("advance_ratio", [-1; 0; 1], ...
                "thrust_coeff", 8.54858e-6 * (2 * pi)^2 / (1.225 * 0.25^4) * ones(3, 1), ...
                "power_coeff", 0.016 * 8.54858e-6 * (2 * pi)^3 / (1.225 * 0.25^5) * ones(3, 1), "diameter_m", 0.25);
            for omega = [0, 0.5, 150, propulsionPropellerL2Test.Hover, 1000]
                a = propulsionPropellerL2Test.oneStep(omega, zeros(3, 1), 1.225, pr, pp);
                b = propulsionPropellerL2Test.oneStep(omega, zeros(3, 1), 1.225, pr, l0);
                testCase.verifyEqual(a.force_frd_n(:, 1:4), b.force_frd_n(:, 1:4), "AbsTol", 1e-12);
                testCase.verifyEqual(a.moment_frd_nm(:, 1:4), b.moment_frd_nm(:, 1:4), "AbsTol", 1e-12);
            end
        end

        function trimReadsTheTable(testCase)
            % 1.2 x C_T: hover speed / sqrt(1.2).
            [~, pp] = propulsionPropellerL2Test.params("advanceRatioTable");
            before = trim_hover(struct("propulsion", pp));
            pp.advance_ratio_table.thrust_coeff = 1.2 * pp.advance_ratio_table.thrust_coeff;
            after = trim_hover(struct("propulsion", pp));
            testCase.verifyEqual(after.rotor_speed_rad_s, before.rotor_speed_rad_s / sqrt(1.2), "RelTol", 1e-9);
        end

        function tableOutsideTheValidityOfBemtIsRejected(testCase)
            [~, pp] = propulsionPropellerL2Test.params("bemt");
            testCase.verifyError(@() propulsion.bemtCoefficientTable(pp.blade, [-0.1; 0]), "propulsion:params");
        end

        function badTablesAreRejected(testCase)
            [pr, pp] = propulsionPropellerL2Test.params("advanceRatioTable");
            step = @(density, pp) propulsionPropellerL2Test.oneStep(500, zeros(3, 1), density, pr, pp);
            good = pp.advance_ratio_table;
            bad = {rmfield(pp, "advance_ratio_table"), pp, pp};
            bad{2}.advance_ratio_table = [good, good];
            bad{3}.advance_ratio_table = rmfield(good, "diameter_m");
            for change = {"advance_ratio", flipud(good.advance_ratio); "advance_ratio", 0 * good.advance_ratio; ...
                    "advance_ratio", good.advance_ratio'; "thrust_coeff", [good.thrust_coeff, good.thrust_coeff]; ...
                    "advance_ratio", 0; "thrust_coeff", good.thrust_coeff(1:end - 1); ...
                    "power_coeff", NaN * good.power_coeff; "power_coeff", single(good.power_coeff); "diameter_m", 0; "diameter_m", -1}'
                bad{end + 1} = pp; %#ok<AGROW>
                bad{end}.advance_ratio_table.(change{1}) = change{2};
            end
            for k = 1:numel(bad)
                testCase.verifyError(@() step(1.225, bad{k}), "propulsion:params", "case " + k);
            end
            testCase.verifyError(@() step(0, pp), "propulsion:input");
        end

        function hoverEqualsL0(testCase, physical)
            % V = 0 at 1.225 kg/m^3: same wrench as gzHover, with rotor scales.
            [pr, l2] = propulsionPropellerL2Test.params(physical);
            [~, l0] = propulsionPropellerL2Test.params("gzHover");
            pr(2).thrust_scale = 0.8;
            pr(3).torque_scale = 0.7;
            for omega = [0, 0.5, 150, propulsionPropellerL2Test.Hover, 1000]
                [a, telemetry] = propulsionPropellerL2Test.oneStep(omega, zeros(3, 1), 1.225, pr, l2);
                b = propulsionPropellerL2Test.oneStep(omega, zeros(3, 1), 1.225, pr, l0);
                testCase.verifyEqual(a.force_frd_n(:, 1:4), b.force_frd_n(:, 1:4), "AbsTol", 1e-10);
                testCase.verifyEqual(a.moment_frd_nm(:, 1:4), b.moment_frd_nm(:, 1:4), "AbsTol", 1e-10);
                testCase.verifyEqual(telemetry.propeller_model_valid, [true(4, 1); false(8, 1)]);
            end
        end

        function thrustScalesWithTheDensity(testCase, physical)
            [pr, pp] = propulsionPropellerL2Test.params(physical);
            a = propulsionPropellerL2Test.oneStep(800, zeros(3, 1), 1.225, pr, pp);
            b = propulsionPropellerL2Test.oneStep(800, zeros(3, 1), 0.9, pr, pp);
            testCase.verifyEqual(b.force_frd_n(3, 1:4), a.force_frd_n(3, 1:4) * 0.9 / 1.225, "RelTol", 1e-12);
            testCase.verifyEqual(b.moment_frd_nm(3, 1:4), a.moment_frd_nm(3, 1:4) * 0.9 / 1.225, "RelTol", 1e-12);
        end

        function climbAndForwardFlightMatchTheDesignTable(testCase)
            % Thrust ratio to hover at sigma 0.091: climb 2 m/s 0.861, descent 1.5 m/s 1.092, forward 5 m/s 1.125,
            % forward 10 m/s 1.358.
            % Body velocity up is -z in FRD.
            [pr, pp] = propulsionPropellerL2Test.params("bemt");
            omega = propulsionPropellerL2Test.Hover;
            hover = propulsionPropellerL2Test.oneStep(omega, zeros(3, 1), 1.225, pr, pp).force_frd_n(3, 1);
            for row = [0 0 -2 0.861; 0 0 1.5 1.092; 5 0 0 1.125; 0 -5 0 1.125; 10 0 0 1.358]'
                wrench = propulsionPropellerL2Test.oneStep(omega, row(1:3), 1.225, pr, pp);
                testCase.verifyEqual(wrench.force_frd_n(3, 1:4) / hover, row(4) * ones(1, 4), "AbsTol", 1e-3);
            end
        end

        function shaftPowerAndDragWorkBalanceTheLosses(testCase)
            % Power balance of one rotor: Q omega + |H| |v_perp| = T V_c + kappa T v_i + P_0, with T, Q and H of the rotor group and
            % the induced velocity solved here from T = 2 rho A v_i sqrt(v_perp^2 + (V_c + v_i)^2). P_0 is the total profile
            % power, rho A (omega R)^3 (sigma C_d0 / 8)(1 + 4.65 mu^2). Rows: body velocity FRD, up is -z.
            [pr, pp] = propulsionPropellerL2Test.params("bemt");
            omega = propulsionPropellerL2Test.Hover;
            rho = 1.1;
            area = pi * 0.1397^2;
            tip = omega * 0.1397;
            for velocity = [0 0 0; 0 0 -3; 0 0 1.5; 5 0 0; 0 -10 0; 9 12 0; 8 -6 -2; 6 0 1]'
                wrench = propulsionPropellerL2Test.oneStep(omega, velocity, rho, pr, pp);
                climb = -velocity(3);
                inPlane = norm(velocity(1:2));
                T = -wrench.force_frd_n(3, 1);
                Q = pr(1).spin_dir * wrench.moment_frd_nm(3, 1);
                dragPower = -wrench.force_frd_n(1:2, 1)' * velocity(1:2);
                induced = fzero(@(v) 2 * rho * area * v * sqrt(inPlane^2 + (climb + v)^2) - T, [0.01, 20], optimset("TolX", 1e-14));
                profile = rho * area * tip^3 * 0.0911 * pp.blade.profile_drag_coeff / 8 * (1 + 4.65 * (inPlane / tip)^2);
                testCase.verifyEqual(Q * omega + dragPower, T * climb + 1.15 * T * induced + profile, "RelTol", 1e-9, mat2str(velocity));
            end
            % The size: k_H v^2 = 8.06428e-5 * 100 N m at 10 m/s, for every rotor, against the unit functions.
            wrench = propulsionPropellerL2Test.oneStep(omega, [10; 0; 0], 1.225, pr, pp);
            [~, total] = propulsion.bemtThrustTorque(omega, 0, 10, 1.225, pp.blade);
            testCase.verifyEqual([pr.spin_dir] .* wrench.moment_frd_nm(3, 1:4), (total - 8.06428e-3) * ones(1, 4), "RelTol", 1e-12);
        end

        function stoppedRotorHasNoDragTorque(testCase)
            % Below 1 rad/s the solve is skipped, so wind across a stopped rotor gives no torque about its axis.
            [pr, pp] = propulsionPropellerL2Test.params("bemt");
            wrench = propulsionPropellerL2Test.oneStep(0, [8; 0; 0], 1.225, pr, pp);
            testCase.verifyEqual(wrench.moment_frd_nm(3, 1:4), zeros(1, 4), "AbsTol", 0);
            torque = arrayfun(@(omega) propulsion.rotorDragTorque(omega, 8, 2e-4), [0 0.5 1-eps 1 900]);
            testCase.verifyEqual(torque, [0 0 0 0.0128 0.0128], "RelTol", 1e-14);   % k_H v^2 from 1 rad/s on
        end

        function rotorWithNegativeTorqueStillSpinsDown(testCase)
            % 5 m/s across a rotor at 60 rad/s, ESC off: the shaft torque is negative (mu = 0.6), smaller than the friction, so the
            % rotor slows down all the way. At 50 rad/s the load changes to torque_scale k_Q omega^2: the acceleration jumps, the speed not.
            [pr, pp] = propulsionPropellerL2Test.params("bemt");
            pp.level.motor = propulsion.MotorModel.dcMotor;
            pp.level.esc = propulsion.EscModel.governor;
            air = struct("air_density_kg_m3", 1.225, "air_velocity_frd_m_s", [5; 0; 0], ...
                "body_rates_frd_rad_s", zeros(3, 1), "height_agl_m", 10, "down_axis_frd", [0; 0; 1]);
            s = propulsion.rotorArrayStepInit(pr, 60);
            [~, torque] = propulsion.propellerStep([60 * ones(4, 1); NaN(8, 1)], air, pr, pp);
            testCase.verifyLessThan(torque(1:4), 0);
            speed = zeros(1, 800);   % 0.2 s
            for n = 1:numel(speed)
                [~, ~, s] = propulsion.rotorArrayStep(zeros(16, 1), s, air, struct("bus_voltage_v", 14.8), pr, pp, 0.00025);
                speed(n) = s(1).omega_rad_s;
            end
            testCase.verifyLessThan(speed(end), 50);
            testCase.verifyLessThan(diff([60 speed]), 0);
            testCase.verifyGreaterThan(diff([60 speed]), -0.1);
            % The negative torque acts on the shaft: the first step loses less speed than by friction alone (no load at all).
            frictionOnly = -pp.motor.torque_constant_nm_a * pp.motor.no_load_current_a / pp.motor.rotor_inertia_kg_m2 * 0.00025;
            testCase.verifyGreaterThan(speed(1) - 60, frictionOnly * (1 - 1e-6));
        end

        function dragIsThatOfGzFull(testCase, physical)
            [pr, l2] = propulsionPropellerL2Test.params(physical);
            [~, l1] = propulsionPropellerL2Test.params("gzFull");
            a = propulsionPropellerL2Test.oneStep(700, [4; -3; 1], 1.225, pr, l2);
            b = propulsionPropellerL2Test.oneStep(700, [4; -3; 1], 1.225, pr, l1);
            testCase.verifyEqual(a.force_frd_n(1:2, 1:4), b.force_frd_n(1:2, 1:4), "AbsTol", 0);
            testCase.verifyLessThan(a.force_frd_n(1, 1), 0, "against the motion");
        end

        function scalesActOnThrustAndTorqueInForwardFlight(testCase, physical)
            % As at gzHover: thrust_scale on T, torque_scale on Q, neither on drag and rolling moment.
            [pr, pp] = propulsionPropellerL2Test.params(physical);
            air = struct("air_density_kg_m3", 1.1, "air_velocity_frd_m_s", [6; 2; -1], "body_rates_frd_rad_s", zeros(3, 1));
            speed = [700 * ones(4, 1); NaN(8, 1)];
            [T, Q, drag, rolling] = propulsion.propellerStep(speed, air, pr, pp);
            pr(2).thrust_scale = 0.8;
            pr(3).torque_scale = 0.7;
            [Ts, Qs, dragS, rollingS] = propulsion.propellerStep(speed, air, pr, pp);
            testCase.verifyEqual(Ts(1:4), T(1:4) .* [1; 0.8; 1; 1], "RelTol", 1e-15);
            testCase.verifyEqual(Qs(1:4), Q(1:4) .* [1; 1; 0.7; 1], "RelTol", 1e-15);
            testCase.verifyEqual(dragS, drag);
            testCase.verifyEqual(rollingS, rolling);
        end

        function rollingMomentsCancelInForwardFlight(testCase, physical)
            % Four equal rotors, v = 5 m/s north: sum 0 at the physical levels, -4 k_roll omega v at gzFull (no spin sign in gz).
            for level = [string(physical), "gzFull"; "0", "1"]
                [pr, pp] = propulsionPropellerL2Test.params(level(1));
                wrench = propulsionPropellerL2Test.oneStep(1000, [5; 0; 0], 1.225, pr, pp);
                testCase.verifyEqual(sum(wrench.moment_frd_nm(1, 1:4)), -4 * 1e-6 * 1000 * 5 * double(level(2)), "AbsTol", 1e-12);
                if level(1) == physical   % a CCW rotor rolls left
                    testCase.verifyEqual(wrench.moment_frd_nm(1, 1:4), -5e-3 * [pr.spin_dir], "AbsTol", 1e-12);
                end
            end
        end

        function bodyRatesGiveEachRotorItsOwnClimbSpeed(testCase, physical)
            % Roll right (p > 0): rotors on the right (y > 0) sink, so they give more thrust than those on the left.
            [pr, pp] = propulsionPropellerL2Test.params(physical);
            wrench = propulsionPropellerL2Test.oneStep(800, zeros(3, 1), 1.225, pr, pp, [2; 0; 0]);
            position = [pr.position_frd_m];
            right = position(2, :) > 0;
            thrust = -wrench.force_frd_n(3, 1:4);
            testCase.verifyGreaterThan(min(thrust(right)), max(thrust(~right)));
        end

        function fastDescentClearsTheFlag(testCase, physical)
            % v_h = 5.80 m/s at the hover speed: the bound of bemt is a descent of 2.90 m/s, for each rotor alone; the table
            % ends at J = -0.08, 2.74 m/s.
            [pr, pp] = propulsionPropellerL2Test.params(physical);
            omega = propulsionPropellerL2Test.Hover;
            [~, slow] = propulsionPropellerL2Test.oneStep(omega, [0; 0; 2.7], 1.225, pr, pp);
            [~, fast] = propulsionPropellerL2Test.oneStep(omega, [0; 0; 3.0], 1.225, pr, pp);
            testCase.verifyEqual(slow.propeller_model_valid(1:4), true(4, 1));
            testCase.verifyEqual(fast.propeller_model_valid(1:4), false(4, 1));
            [~, mixed] = propulsionPropellerL2Test.oneStep([omega; 1000; omega; 1000], [0; 0; 3.0], 1.225, pr, pp);
            testCase.verifyEqual(mixed.propeller_model_valid(1:4), [false; true; false; true]);
        end

        function trimSpeedFollowsTheDensity(testCase, physical)
            % Hover: T = (rho / rho_0) k_F omega^2, so omega = omega_L0 sqrt(rho_0 / rho).
            [~, pp] = propulsionPropellerL2Test.params(physical);
            low = trim_hover(struct());
            sea = trim_hover(struct("propulsion", pp));
            testCase.verifyEqual(sea.rotor_speed_rad_s, low.rotor_speed_rad_s, "RelTol", 1e-9);
            air = environment_params().environment_params;
            air.level.atmosphere = env.AtmosphereModel.isaAltitude;
            air.origin_altitude_amsl_m = 1990;   % the trim is 10 m above the origin: 2000 m, 1.00649 kg/m^3
            high = trim_hover(struct("propulsion", pp, "environment", air));
            testCase.verifyEqual(high.rotor_speed_rad_s, low.rotor_speed_rad_s * sqrt(1.225 / 1.00649), "RelTol", 5e-6);
        end

        function badInputsAreRejected(testCase)
            [pr, pp] = propulsionPropellerL2Test.params("bemt");
            step = @(density, pp) propulsionPropellerL2Test.oneStep(500, zeros(3, 1), density, pr, pp);
            testCase.verifyError(@() step(1.225, rmfield(pp, "blade")), "propulsion:params");
            two = pp;
            two.blade = [pp.blade, pp.blade];
            testCase.verifyError(@() step(1.225, two), "propulsion:params");
            for field = string(fieldnames(pp.blade))'
                for value = {0, -1, NaN, single(1), true, [], [1 1], [1; 1]}
                    bad = pp;
                    bad.blade.(field) = value{1};
                    testCase.verifyError(@() step(1.225, bad), "propulsion:params", field);
                end
            end
            for density = {0, -1, NaN, single(1), [1 1]}
                testCase.verifyError(@() step(density{1}, pp), "propulsion:input");
            end
            pr(3).spin_dir = 0.5;   % the model block calls the stage without rotorArrayStep
            air = struct("air_density_kg_m3", 1.1, "air_velocity_frd_m_s", zeros(3, 1), "body_rates_frd_rad_s", zeros(3, 1));
            testCase.verifyError(@() propulsion.propellerStep(zeros(12, 1), air, pr, pp), "propulsion:params");
        end
    end

    methods (Static)
        function [pr, pp] = params(level)
            entries = rotor_params();
            pr = entries.p_rotor;
            pp = entries.p_propulsion;
            pp.level.propeller = propulsion.PropellerModel.(level);
        end

        function [wrench, telemetry] = oneStep(omega, airVelocity, density, pr, pp, bodyRates)
            % Command equal to the speed: the speed stays.
            if nargin < 6, bodyRates = zeros(3, 1); end
            omega = omega .* ones(4, 1);
            air = struct("air_density_kg_m3", density, "air_velocity_frd_m_s", airVelocity, ...
                "body_rates_frd_rad_s", bodyRates, "height_agl_m", 10, "down_axis_frd", [0; 0; 1]);
            [wrench, telemetry] = propulsion.rotorArrayStep([omega; zeros(12, 1)], propulsion.rotorArrayStepInit(pr, omega), ...
                air, struct("bus_voltage_v", 14.8), pr, pp, 0.00025);
        end
    end
end
