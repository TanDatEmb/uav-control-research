classdef propulsionGroundEffectTest < matlab.unittest.TestCase
    % Ground effect and vortex-ring flag (issue #154, docs/PLANT_ARCHITECTURE.md 7.2 L3), alone and in the rotor group.
    %   Cheeseman-Bennett: T_IGE / T = 1 / (1 - (R / (4 h_r))^2), h_r / R held at 0.5 below that height; the gain fades to
    %   exactly 1 between h_r = 4 R and 8 R. Vortex ring: -2 v_h < V_c < -0.5 v_h, v_h = sqrt(T / (2 rho pi R^2)).
    % Constants typed here, not read from config: R 0.1397 m, k_F 8.54858e-06 N s^2/rad^2, hub 0.06 m above the origin.

    properties (Constant)
        R = 0.1397;
        KF = 8.54858e-6;
        Hub = [0.174; 0.174; -0.06];
        Down = [0; 0; 1];
    end

    properties (TestParameter)
        level = {'gzHover', 'gzFull', 'bemt', 'advanceRatioTable'};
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
        function matchesTheFormulaAtThreeHeights(testCase)
            % h_r = R: 1/(1 - 1/16) = 16/15; h_r = 2 R: 64/63; h_r = 3 R: 144/143.
            expected = [16/15, 64/63, 144/143];
            for k = 1:3
                factor = propulsion.groundEffectFactor(k * testCase.R - 0.06, testCase.Down, testCase.Hub, testCase.R);
                testCase.verifyEqual(factor, expected(k), "AbsTol", 1e-12);
            end
        end

        function restingOnTheSkidsGivesOnePointFivePercent(testCase)
            % docs/PLANT_ARCHITECTURE.md 7.2: h_r / R = 2.05 on the skids, +1.5 % thrust.
            factor = propulsion.groundEffectFactor(2.05 * testCase.R - 0.06, testCase.Down, testCase.Hub, testCase.R);
            testCase.verifyEqual(factor, 1.0151, "AbsTol", 5e-5);
        end

        function farFromTheGroundIsExactlyOne(testCase)
            % The current level multiplied by the factor keeps every bit from h_r = 8 R (1.12 m) up.
            entries = rotor_params();
            s = propulsion.rotorArrayStepInit(entries.p_rotor, 769.4);
            env = struct("air_density_kg_m3", 1.225, "air_velocity_frd_m_s", zeros(3, 1), "body_rates_frd_rad_s", zeros(3, 1), ...
                "height_agl_m", 10, "down_axis_frd", testCase.Down);
            [~, tel] = propulsion.rotorArrayStep(769.4 * ones(16, 1), s, env, struct("bus_voltage_v", 14.8), ...
                entries.p_rotor, entries.p_propulsion, 0.00025);
            testCase.assertGreaterThan(tel.rotor_thrust_n(1), 5);
            for height = [8 * testCase.R - 0.06, 2, 10, 1000]
                factor = propulsion.groundEffectFactor(height, testCase.Down, testCase.Hub, testCase.R);
                testCase.verifyEqual(factor * tel.rotor_thrust_n(1), tel.rotor_thrust_n(1));
            end
            testCase.verifyGreaterThan(propulsion.groundEffectFactor(7.9 * testCase.R - 0.06, testCase.Down, testCase.Hub, testCase.R), 1);
        end

        function gainFallsWithoutStepsToOne(testCase)
            ratio = 0.3:0.001:9;
            heights = testCase.R * ratio;
            factor = zeros(size(heights));
            for k = 1:numel(heights)
                factor(k) = propulsion.groundEffectFactor(heights(k), testCase.Down, zeros(3, 1), testCase.R);
            end
            testCase.verifyLessThanOrEqual(max(diff(factor)), 1e-15, "never rises with height");
            testCase.verifyLessThan(max(abs(diff(factor))), 2e-3, "no step");
            % Second derivative over h_r / R from 3.5 to 9: a step or a kink at 4 R or 8 R would give 0.2 or more.
            testCase.verifyLessThan(max(abs(diff(factor(ratio > 3.5), 2))) / 0.001^2, 0.02, "no kink");
            % The gain is 1 / ((4 h_r / R)^2 - 1) times 27/32, 1/2, 5/32 at 5 R, 6 R, 7 R.
            expected = 1 + [27/32 / 399, 1/2 / 575, 5/32 / 783];
            for k = 1:3
                fade = propulsion.groundEffectFactor((4 + k) * testCase.R, testCase.Down, zeros(3, 1), testCase.R);
                testCase.verifyEqual(fade, expected(k), "AbsTol", 1e-12);
            end
        end

        function heldBelowHalfARadius(testCase)
            % 1/(1 - 1/4) = 4/3 at h_r = 0.5 R, held at and below the ground (contact penetration).
            for height = [0.5, 0.25, 0.1, 0, -0.5] * testCase.R
                factor = propulsion.groundEffectFactor(height, testCase.Down, zeros(3, 1), testCase.R);
                testCase.verifyEqual(factor, 4/3, "AbsTol", 1e-12);
            end
        end

        function tiltChangesTheHubHeight(testCase)
            % Roll right 90 deg: down is body +y (down_axis_frd = [0; 1; 0]). A hub at y = +0.1 is 0.1 m below the origin.
            down = [0; 1; 0];
            low = propulsion.groundEffectFactor(3 * testCase.R, down, [0; testCase.R; 0], testCase.R);
            high = propulsion.groundEffectFactor(3 * testCase.R, down, [0; -testCase.R / 2; 0], testCase.R);
            testCase.verifyEqual(low, 64/63, "AbsTol", 1e-12, "h_r = 2 R");
            testCase.verifyEqual(high, 1 / (1 - (1/14)^2), "AbsTol", 1e-12, "h_r = 3.5 R");
        end

        function inducedVelocityAtHover(testCase)
            % 7.1: T_h 5.061 N gives v_h 5.80 m/s. T = 2 rho A v^2 with v = 3 gives back 3. No thrust: 0.
            testCase.verifyEqual(propulsion.hoverInducedVelocity(5.061, 1.225, testCase.R), 5.80, "AbsTol", 5e-3);
            T = 2 * 0.9 * pi * 0.2^2 * 3^2;
            testCase.verifyEqual(propulsion.hoverInducedVelocity(T, 0.9, 0.2), 3, "AbsTol", 1e-12);
            testCase.verifyEqual(propulsion.hoverInducedVelocity(0, 1.225, testCase.R), 0);
            testCase.verifyEqual(propulsion.hoverInducedVelocity(-1e-3, 1.225, testCase.R), 0, "windmilling rotor");
        end

        function flagSwitchesAtBothDescentBounds(testCase)
            vh = 5.8;
            step = 1e-9;
            speed = [4, 0, -0.5 * vh + step, -0.5 * vh, -0.5 * vh - step, -vh, -2 * vh + step, -2 * vh, -2 * vh - step, -20];
            inside = [false, false, false, false, true, true, true, false, false, false];
            for k = 1:numel(speed)
                testCase.verifyEqual(propulsion.inVortexRing(speed(k), vh), inside(k), sprintf("V_c = %.10g", speed(k)));
            end
        end

        function boundsScaleWithTheRotorSpeed(testCase)
            % PX4 descent 1.5 m/s is outside at hover speed (0.26 v_h) and inside at 300 rad/s (v_h 2.26 m/s).
            fast = propulsion.hoverInducedVelocity(testCase.KF * 769.4^2, 1.225, testCase.R);
            slow = propulsion.hoverInducedVelocity(testCase.KF * 300^2, 1.225, testCase.R);
            testCase.verifyFalse(propulsion.inVortexRing(-1.5, fast));
            testCase.verifyTrue(propulsion.inVortexRing(-1.5, slow));
            testCase.verifyFalse(propulsion.inVortexRing(-1.5, 0), "a stopped rotor has no vortex ring");
        end

        function groundEffectActsOnTheThrustOfTheGroup(testCase, level)
            % Hub at h_r = R, 2 R, 3 R: 16/15, 64/63, 144/143 on the thrust, nothing on the torque and the in-plane drag.
            [pr, pp] = propulsionGroundEffectTest.params(level);
            on = pp;
            on.ground_effect = true;
            expected = [16/15, 64/63, 144/143];
            for k = 1:3
                air = propulsionGroundEffectTest.air([4; 0; -1], k * testCase.R - 0.06);
                [far, farTel] = propulsionGroundEffectTest.group(700, air, pr, pp);
                [near, nearTel] = propulsionGroundEffectTest.group(700, air, pr, on);
                testCase.verifyEqual(nearTel.rotor_thrust_n(1:4), expected(k) * farTel.rotor_thrust_n(1:4), "RelTol", 1e-12);
                testCase.verifyEqual(near.force_frd_n(3, 1:4), expected(k) * far.force_frd_n(3, 1:4), "RelTol", 1e-12);
                testCase.verifyEqual(near.force_frd_n(1:2, :), far.force_frd_n(1:2, :));
                testCase.verifyEqual(near.moment_frd_nm, far.moment_frd_nm);
            end
            high = propulsionGroundEffectTest.air([4; 0; -1], 8 * testCase.R - 0.06);
            [near, nearTel] = propulsionGroundEffectTest.group(700, high, pr, on);
            [far, farTel] = propulsionGroundEffectTest.group(700, high, pr, pp);
            testCase.verifyEqual({near, nearTel}, {far, farTel}, "every bit from h_r = 8 R");
        end

        function rollMakesTheLowRotorsStronger(testCase)
            % Roll right 30 deg: hubs at y > 0 are lower.
            [pr, pp] = propulsionGroundEffectTest.params("gzHover");
            pp.ground_effect = true;
            air = propulsionGroundEffectTest.air(zeros(3, 1), 0.3);
            air.down_axis_frd = [0; 0.5; sqrt(3) / 2];
            [~, telemetry] = propulsionGroundEffectTest.group(700, air, pr, pp);
            position = [pr.position_frd_m];
            low = position(2, :) > 0;
            testCase.verifyGreaterThan(min(telemetry.rotor_thrust_n(low)), 1.005 * max(telemetry.rotor_thrust_n(~low)));
        end

        function vortexRingOnlyClearsTheFlag(testCase, level)
            % 700 rad/s: T = 4.18880 N at 1.225 kg/m^3, v_h = 5.2807 m/s at any density. Flag false for a descent from
            % 2.640 to 10.561 m/s; the propeller level may clear it elsewhere too, the switch never sets it
            % (bemt clears it below -0.5 v_h, the table below J = -0.08, so the switch itself shows at gzHover and gzFull).
            [pr, pp] = propulsionGroundEffectTest.params(level);
            on = pp;
            on.vortex_ring = true;
            vh = 5.2807;
            for density = [1.225, 0.9]
                for ratio = [-2.01, -1.99, -1, -0.51, -0.49, 0, 1]
                    air = propulsionGroundEffectTest.air([0; 0; -ratio * vh], 10);
                    air.air_density_kg_m3 = density;
                    [plain, own] = propulsionGroundEffectTest.group(700, air, pr, pp);
                    [ringed, tel] = propulsionGroundEffectTest.group(700, air, pr, on);
                    inside = ratio > -2 && ratio < -0.5;
                    testCase.verifyEqual(tel.propeller_model_valid(1:4), own.propeller_model_valid(1:4) & ~inside);
                    testCase.verifyEqual(ringed, plain, "a flag only");
                end
            end
            [~, tel] = propulsionGroundEffectTest.group(0.5, propulsionGroundEffectTest.air([0; 0; 0.005], 10), pr, on);
            testCase.verifyTrue(all(tel.propeller_model_valid(1:4)), "below 1 rad/s the flag stays");
            testCase.verifyFalse(any(tel.propeller_model_valid(5:12)));
        end

        function rollRatePutsOnlyTheFallingSideInTheVortexRing(testCase)
            % Descent at the bound 0.5 v_h with a roll rate of 1 rad/s to the right: the hubs at y > 0 fall 0.174 m/s faster
            % and are inside, those at y < 0 are outside. Without the rate all are outside.
            [pr, pp] = propulsionGroundEffectTest.params("gzHover");
            pp.vortex_ring = true;
            air = propulsionGroundEffectTest.air([0; 0; 0.499 * 5.2807], 10);
            [~, straight] = propulsionGroundEffectTest.group(700, air, pr, pp);
            air.body_rates_frd_rad_s = [1; 0; 0];
            [~, rolling] = propulsionGroundEffectTest.group(700, air, pr, pp);
            position = [pr.position_frd_m];
            testCase.verifyTrue(all(straight.propeller_model_valid(1:4)));
            testCase.verifyEqual(rolling.propeller_model_valid(1:4)', position(2, :) < 0);
        end

        function badInputsAreRejectedWhenSwitchedOn(testCase)
            [pr, pp] = propulsionGroundEffectTest.params("gzHover");
            air = propulsionGroundEffectTest.air(zeros(3, 1), 1);
            for name = ["ground_effect", "vortex_ring"]
                on = pp;
                on.(name) = true;
                testCase.verifyError(@() propulsionGroundEffectTest.group(700, air, pr, rmfield(on, "blade")), "propulsion:params");
                on.blade.radius_m = 0;
                testCase.verifyError(@() propulsionGroundEffectTest.group(700, air, pr, on), "propulsion:params");
            end
            on = pp;
            on.ground_effect = true;
            bad = air;
            bad.height_agl_m = NaN;
            testCase.verifyError(@() propulsionGroundEffectTest.group(700, bad, pr, on), "propulsion:input");
            on = pp;
            on.vortex_ring = true;
            bad = air;
            bad.air_density_kg_m3 = 0;
            testCase.verifyError(@() propulsionGroundEffectTest.group(700, bad, pr, on), "propulsion:input");
            speed = [700; NaN; 700; 700; NaN(8, 1)];   % rotor 2; the slots after rotor 4 may hold NaN
            valid = [true(4, 1); false(8, 1)];
            testCase.verifyError(@() propulsion.vortexRingStep(speed, air, valid, pr, on), "propulsion:input");
            speed(2) = 700;
            testCase.verifyEqual(propulsion.vortexRingStep(speed, air, valid, pr, on), valid);
        end
    end

    methods (Static)
        function [pr, pp] = params(level)
            entries = rotor_params();
            pr = entries.p_rotor;
            pp = entries.p_propulsion;
            pp.level.propeller = propulsion.PropellerModel.(level);
        end

        function air = air(velocity, height)
            air = struct("air_density_kg_m3", 1.225, "air_velocity_frd_m_s", velocity, "body_rates_frd_rad_s", zeros(3, 1), ...
                "height_agl_m", height, "down_axis_frd", [0; 0; 1]);
        end

        function [wrench, telemetry] = group(omega, air, pr, pp)
            % Command equal to the speed: the speed stays.
            [wrench, telemetry] = propulsion.rotorArrayStep([omega * ones(4, 1); zeros(12, 1)], ...
                propulsion.rotorArrayStepInit(pr, omega), air, struct("bus_voltage_v", 14.8), pr, pp, 0.00025);
        end
    end
end
