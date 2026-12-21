classdef loopAttitudeStepTest < matlab.unittest.TestCase
    % Closed attitude loop (issue #53, tools/run_loop.m with attitude_control on, position loop off): a 10 degree roll step
    % in the air at hover thrust on the x500_corrected profile. Prediction with PX4 defaults (linear model, +-30 %): rise
    % 0.38 s, overshoot 0 %, settle 0.84 s. Gates are the D-3 option (a) set: rise <= 0.5 s, overshoot <= 10 %, settle <=
    % 1.1 s, steady-state <= 0.1 deg, cross-axis <= 0.5 deg. Metric definitions as in the spec (issue #57): rise 10-90 %,
    % overshoot = peak over final, settle = last time outside the 2 % band, steady-state = mean of the last 2 s.

    properties (Constant)
        StepTime = 0.5;     % s, the setpoint steps here (the loop starts level, the reference snaps at t = 0)
        Duration = 4;       % s
    end

    methods (TestClassSetup)
        function addFolders(testCase)
            root = fileparts(fileparts(mfilename("fullpath")));
            for folder = ["src", "tools", "config/vehicle", "config/alloc", "config/ctrl", "config/estimator", "config/profiles", "config/env", "config/power"]
                testCase.applyFixture(matlab.unittest.fixtures.PathFixture(fullfile(root, folder)));
            end
        end
    end

    methods (Test)
        function rollStepMeetsTheD3Gates(testCase)
            [t, roll, pitchYaw] = loopAttitudeStepTest.rollStep(10);
            m = loopAttitudeStepTest.metrics(t, roll, loopAttitudeStepTest.StepTime);
            testCase.verifyLessThanOrEqual(m.rise_s, 0.5, "rise 10-90 %");
            testCase.verifyLessThanOrEqual(m.overshoot_pct, 10, "overshoot");
            testCase.verifyLessThanOrEqual(m.settle_s, 1.1, "settle (last time outside 2 %)");
            testCase.verifyLessThanOrEqual(abs(m.final_deg - 10), 0.1, "steady-state error, deg");
            testCase.verifyLessThanOrEqual(max(abs(pitchYaw), [], "all"), 0.5, "cross-axis, deg");
            % The linear prediction (rise 0.38 s, settle 0.84 s, +-30 %) holds with margin on the corrected profile:
            testCase.verifyEqual(m.rise_s, 0.38, "AbsTol", 0.38 * 0.3, "predicted rise");
            testCase.verifyEqual(m.settle_s, 0.84, "AbsTol", 0.84 * 0.3, "predicted settle");
        end

        function hoverThrustFollowsTheProfile(testCase)
            % Sanity of the derivation: the value the profile documents (exact normalised hover thrust 0.5963).
            testCase.verifyEqual(loopAttitudeStepTest.hoverThrust("x500_corrected"), 0.5963, "AbsTol", 1e-4);
        end

        function oppositeStepIsTheMirrorImage(testCase)
            [~, rollUp] = loopAttitudeStepTest.rollStep(10);
            [~, rollDown] = loopAttitudeStepTest.rollStep(-10);
            testCase.verifyEqual(rollDown, -rollUp, "AbsTol", 1e-3, "-10 deg mirrors +10 deg (deg)");
        end

        function noSetpointStepKeepsTheVehicleLevel(testCase)
            [~, roll, pitchYaw] = loopAttitudeStepTest.rollStep(0);
            testCase.verifyLessThan(max(abs([roll; pitchYaw(:)])), 1e-6, "level hover stays level (deg)");
        end
    end

    methods (Static, Access = private)
        function thrust = hoverThrust(profile)
            % Normalised hover thrust: the rotor thrust that carries the weight (mass g / 4 each, T = kF w^2) is turned into the
            % ESC command of the linear SIM_GZ_EC_MIN..MAX map, and the PX4 thrust model THR_MDL_FAC (thrust = (1 - f) c + f c^2,
            % c the command) gives the normalised thrust. x500_corrected: 0.5963 (config/profiles/x500_corrected.m).
            v = rigid_body_params().rigid_body_params;
            entries = feval(profile);
            f = entries.(profile).THR_MDL_FAC;
            speed = sqrt(v.mass_kg * v.gravity_m_s2 / 4 / v.motor_thrust_coeff_n_s2);
            c = (speed - v.motor_speed_min_rad_s) / (v.motor_speed_max_rad_s - v.motor_speed_min_rad_s);
            thrust = (1 - f) * c + f * c ^ 2;
        end

        function [t, rollDeg, pitchYawDeg] = rollStep(stepDeg)
            % Level start in the air, hover thrust of the profile, attitude setpoint identity then roll stepDeg at 0.5 s.
            a = deg2rad(stepDeg);
            profile = "x500_corrected";
            cfg = struct("duration_s", loopAttitudeStepTest.Duration, "profile", profile, ...
                "initial_state", [0; 0; -10; 0; 0; 0; 1; 0; 0; 0; 0; 0; 0], "thrust_sp", [0; 0; -loopAttitudeStepTest.hoverThrust(profile)], ...
                "attitude_control", true, "attitude_sp_times_s", [0 loopAttitudeStepTest.StepTime], ...
                "attitude_sp_q", [1 cos(a / 2); 0 sin(a / 2); 0 0; 0 0]);
            log = run_loop(cfg);
            q = log.state(:, 7:10);
            % roll, pitch, yaw of the ZYX Euler angles (test-side formula)
            rollDeg = rad2deg(atan2(2 * (q(:, 1) .* q(:, 2) + q(:, 3) .* q(:, 4)), 1 - 2 * (q(:, 2) .^ 2 + q(:, 3) .^ 2)));
            pitchDeg = rad2deg(asin(2 * (q(:, 1) .* q(:, 3) - q(:, 4) .* q(:, 2))));
            yawDeg = rad2deg(atan2(2 * (q(:, 1) .* q(:, 4) + q(:, 2) .* q(:, 3)), 1 - 2 * (q(:, 3) .^ 2 + q(:, 4) .^ 2)));
            t = log.time_s;
            pitchYawDeg = [pitchDeg yawDeg];
        end

        function m = metrics(t, y, t0)
            % Step metrics of y (deg) after the step at t0.
            i0 = find(t >= t0, 1);
            y = y(i0:end); tt = t(i0:end) - t0;
            final = mean(y(tt >= tt(end) - 2));
            lo = 0.1 * final; hi = 0.9 * final;
            tLo = tt(find(y >= lo, 1)); tHi = tt(find(y >= hi, 1));
            m.rise_s = tHi - tLo;
            m.overshoot_pct = max(0, (max(y) - final) / final * 100);
            outside = abs(y - final) > 0.02 * abs(final);
            if any(outside)
                m.settle_s = tt(find(outside, 1, "last") + 1);
            else
                m.settle_s = 0;
            end
            m.final_deg = final;
        end
    end
end
