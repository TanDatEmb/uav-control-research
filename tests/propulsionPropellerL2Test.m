classdef propulsionPropellerL2Test < matlab.unittest.TestCase
    % Propeller level bemt in the rotor group (issue #60, docs/PLANT_ARCHITECTURE.md 7.2 L2): propulsion.rotorArrayStep,
    % trim_hover and the blade data of config/vehicle/rotor_params.m. The bemt functions themselves:
    % tests/propulsionBemtTest.m; against the scalar reference: tests/propulsionStagesTest.m; in flight:
    % tests/modelVariantTest.m.

    properties (Constant)
        Hover = 769.4   % rad/s, close to the hover speed of the X500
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

        function hoverEqualsL0(testCase)
            % V = 0 at 1.225 kg/m^3: same wrench as gzHover, with rotor scales.
            [pr, l2] = propulsionPropellerL2Test.params("bemt");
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

        function thrustScalesWithTheDensity(testCase)
            [pr, pp] = propulsionPropellerL2Test.params("bemt");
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

        function dragIsThatOfGzFull(testCase)
            [pr, l2] = propulsionPropellerL2Test.params("bemt");
            [~, l1] = propulsionPropellerL2Test.params("gzFull");
            a = propulsionPropellerL2Test.oneStep(700, [4; -3; 1], 1.225, pr, l2);
            b = propulsionPropellerL2Test.oneStep(700, [4; -3; 1], 1.225, pr, l1);
            testCase.verifyEqual(a.force_frd_n(1:2, 1:4), b.force_frd_n(1:2, 1:4), "AbsTol", 0);
            testCase.verifyLessThan(a.force_frd_n(1, 1), 0, "against the motion");
        end

        function scalesActOnThrustAndTorqueInForwardFlight(testCase)
            % As at gzHover: thrust_scale on T, torque_scale on Q, neither on drag and rolling moment.
            [pr, pp] = propulsionPropellerL2Test.params("bemt");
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

        function rollingMomentsCancelInForwardFlight(testCase)
            % Four equal rotors, v = 5 m/s north: sum 0 at bemt, -4 mu_1 omega v at gzFull (no spin sign in gz).
            for level = ["bemt", "gzFull"; "0", "1"]
                [pr, pp] = propulsionPropellerL2Test.params(level(1));
                wrench = propulsionPropellerL2Test.oneStep(1000, [5; 0; 0], 1.225, pr, pp);
                testCase.verifyEqual(sum(wrench.moment_frd_nm(1, 1:4)), -4 * 1e-6 * 1000 * 5 * double(level(2)), "AbsTol", 1e-12);
                if level(1) == "bemt"   % a CCW rotor rolls left
                    testCase.verifyEqual(wrench.moment_frd_nm(1, 1:4), -5e-3 * [pr.spin_dir], "AbsTol", 1e-12);
                end
            end
        end

        function bodyRatesGiveEachRotorItsOwnClimbSpeed(testCase)
            % Roll right (p > 0): rotors on the right (y > 0) sink, so they give more thrust than those on the left.
            [pr, pp] = propulsionPropellerL2Test.params("bemt");
            wrench = propulsionPropellerL2Test.oneStep(800, zeros(3, 1), 1.225, pr, pp, [2; 0; 0]);
            position = [pr.position_frd_m];
            right = position(2, :) > 0;
            thrust = -wrench.force_frd_n(3, 1:4);
            testCase.verifyGreaterThan(min(thrust(right)), max(thrust(~right)));
        end

        function fastDescentClearsTheFlag(testCase)
            % v_h = 5.80 m/s at the hover speed: the bound is a descent of 2.90 m/s, for each rotor alone.
            [pr, pp] = propulsionPropellerL2Test.params("bemt");
            omega = propulsionPropellerL2Test.Hover;
            [~, slow] = propulsionPropellerL2Test.oneStep(omega, [0; 0; 2.8], 1.225, pr, pp);
            [~, fast] = propulsionPropellerL2Test.oneStep(omega, [0; 0; 3.0], 1.225, pr, pp);
            testCase.verifyEqual(slow.propeller_model_valid(1:4), true(4, 1));
            testCase.verifyEqual(fast.propeller_model_valid(1:4), false(4, 1));
            [~, mixed] = propulsionPropellerL2Test.oneStep([omega; 1000; omega; 1000], [0; 0; 3.0], 1.225, pr, pp);
            testCase.verifyEqual(mixed.propeller_model_valid(1:4), [false; true; false; true]);
        end

        function trimSpeedFollowsTheDensity(testCase)
            % Hover: T = (rho / rho_0) k_F omega^2, so omega = omega_L0 sqrt(rho_0 / rho).
            [~, pp] = propulsionPropellerL2Test.params("bemt");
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
