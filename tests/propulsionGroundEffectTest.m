classdef propulsionGroundEffectTest < matlab.unittest.TestCase
    % Ground effect and vortex-ring flag (issue #154, docs/PLANT_ARCHITECTURE.md 7.2 L3). Not wired into the rotor group yet.
    %   Cheeseman-Bennett: T_IGE / T = 1 / (1 - (R / (4 z_h))^2), z_h / R held at 0.5 below that height; the gain fades to
    %   exactly 1 between z_h = 4 R and 8 R. Vortex ring: -2 v_h < V_c < -0.5 v_h, v_h = sqrt(T / (2 rho pi R^2)).
    % Constants typed here, not read from config: R 0.1397 m, k_F 8.54858e-06 N s^2, hub 0.06 m above the origin.

    properties (Constant)
        R = 0.1397;
        KF = 8.54858e-6;
        Hub = [0.174; 0.174; -0.06];
        Down = [0; 0; 1];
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
            % z_h = R: 1/(1 - 1/16) = 16/15; z_h = 2 R: 64/63; z_h = 3 R: 144/143.
            expected = [16/15, 64/63, 144/143];
            for k = 1:3
                factor = propulsion.groundEffectFactor(k * testCase.R - 0.06, testCase.Down, testCase.Hub, testCase.R);
                testCase.verifyEqual(factor, expected(k), "AbsTol", 1e-12);
            end
        end

        function restingOnTheSkidsGivesOnePointFivePercent(testCase)
            % docs/PLANT_ARCHITECTURE.md 7.2: z_h / R = 2.05 on the skids, +1.5 % thrust.
            factor = propulsion.groundEffectFactor(2.05 * testCase.R - 0.06, testCase.Down, testCase.Hub, testCase.R);
            testCase.verifyEqual(factor, 1.0151, "AbsTol", 5e-5);
        end

        function farFromTheGroundIsExactlyOne(testCase)
            % The current level multiplied by the factor keeps every bit from z_h = 8 R (1.12 m) up.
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
            % Second derivative over z_h / R from 3.5 to 9: a step or a kink at 4 R or 8 R would give 0.2 or more.
            testCase.verifyLessThan(max(abs(diff(factor(ratio > 3.5), 2))) / 0.001^2, 0.02, "no kink");
            % The gain is 1 / ((4 z_h / R)^2 - 1) times 27/32, 1/2, 5/32 at 5 R, 6 R, 7 R.
            expected = 1 + [27/32 / 399, 1/2 / 575, 5/32 / 783];
            for k = 1:3
                fade = propulsion.groundEffectFactor((4 + k) * testCase.R, testCase.Down, zeros(3, 1), testCase.R);
                testCase.verifyEqual(fade, expected(k), "AbsTol", 1e-12);
            end
        end

        function heldBelowHalfARadius(testCase)
            % 1/(1 - 1/4) = 4/3 at z_h = 0.5 R, held at and below the ground (contact penetration).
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
            testCase.verifyEqual(low, 64/63, "AbsTol", 1e-12, "z_h = 2 R");
            testCase.verifyEqual(high, 1 / (1 - (1/14)^2), "AbsTol", 1e-12, "z_h = 3.5 R");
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
    end
end
