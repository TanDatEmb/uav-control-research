classdef firstFlightAcceptanceTest < matlab.unittest.TestCase
    % Acceptance gates of the First flight milestone (issue #57), PX4 default gains, x500_corrected profile. The gates come
    % from the predictions of D-3, B-3 and #57 (yaw step and impulse), never from measured output.
    %   S1  full flight (config/scenario_first_flight.m) through models/uav_first_flight.slx: the gates are on the model log.
    %       The same metrics on the run_loop log are an oracle: every gate margin must be at least 10 x the difference.
    %   S2-S4  roll, pitch and yaw 10 deg steps, S5 trim hover, S6 impulse: in the air through tools/run_loop.m, because the
    %       model starts disarmed on the ground; modelEquivalenceTest keeps both equal.
    % Yaw gates (Owner decision 2026-12-22 on #57): 1.3 x the prediction written before the first run, the margin of D-3 (roll
    % rise 0.38 -> 0.5 s, settle 0.84 -> 1.1 s), rounded up: rise 0.455 -> 0.6 s, settle 4.86 -> 6.4 s, overshoot 40.2 -> 53 %.
    % Prediction: https://github.com/TanDatEmb/uav-control-research/issues/57#issuecomment-7943765880. PX4 v1.18.0
    % (935addf1) airframe 4001_gz_x500 overrides no yaw gain, so the 40 % comes from the PX4 defaults.
    % Motor commands are normalised over the motor speed range (0 at SIM_GZ_EC_MIN, 1 at SIM_GZ_EC_MAX).

    properties (Constant)
        Hold = 2;              % s, a hold is the last 2 s of a position phase (the steady-state window)
        YawStepDuration = 12.5;   % s, step at 0.5 s: predicted settle 4.86 s, gate 6.4 s, then the steady-state window
    end

    properties
        Flight      % S1 metrics on the model log
        Oracle      % S1 metrics on the run_loop log
        RunTime     % s, wall time of sim() for S1 on the model
    end

    methods (TestClassSetup)
        function setUp(testCase)
            root = fileparts(fileparts(mfilename("fullpath")));
            for folder = ["src", "tools", "tests", "config", "config/vehicle", "config/alloc", "config/ctrl", "config/estimator", ...
                    "config/profiles", "config/env", "config/power"]
                testCase.applyFixture(matlab.unittest.fixtures.PathFixture(fullfile(root, folder)));
            end
            model = "uav_first_flight";
            if ~bdIsLoaded(model)
                testCase.addTeardown(@() close_system(model, 0));
            end
            cfg = runLoopGoldenTest.firstFlight();
            log = run_flight(cfg);
            testCase.RunTime = log.sim_time_s;
            detector = log.signals.vehicle_land_detected;
            testCase.Flight = firstFlightAcceptanceTest.flightMetrics(cfg, log, seconds(detector.Time), detector.landed);
            log = run_loop(cfg);
            testCase.Oracle = firstFlightAcceptanceTest.flightMetrics(cfg, log, log.time_s, log.landed);
        end
    end

    methods (Test)
        function horizontalStep(testCase)
            % S1 phase 2, 2 m north.
            m = testCase.Flight;
            testCase.verifyEqual(m.xy_final_m, 2, "RelTol", 0.02, "reaches the setpoint");
            testCase.gate("S1 XY settle, s", m.xy_settle_s, 9);
            testCase.gate("S1 XY overshoot, %", m.xy_overshoot_pct, 20);
        end

        function verticalStep(testCase)
            % S1 phase 3, 0.5 m up.
            m = testCase.Flight;
            testCase.verifyEqual(m.z_final_m, 0.5, "RelTol", 0.02, "reaches the setpoint");
            testCase.gate("S1 Z settle, s", m.z_settle_s, 5.2);
            testCase.gate("S1 Z overshoot, %", m.z_overshoot_pct, 5);
        end

        function touchdown(testCase)
            m = testCase.Flight;
            testCase.verifyEqual(m.end_s, 45, "AbsTol", 1e-9, "scenario end");
            testCase.verifyGreaterThan(m.contact_vz_m_s, 0, "moving down at the contact");
            testCase.gate("S1 touchdown |vz|, m/s", abs(m.contact_vz_m_s), 0.8);
            testCase.gate("S1 landed after first contact, s", m.landed_after_s, 4);
        end

        function motorCommands(testCase)
            m = testCase.Flight;
            testCase.gate("S1 smallest hold command", m.hold_min, 0.05, "above");
            testCase.gate("S1 largest hold command", m.hold_max, 0.95);
            testCase.verifyLessThan(m.saturated_pct, 5, "saturated samples in flight, %");
            testCase.gate("S1 saturated samples, %", m.saturated_pct, 5);
        end

        function runTime(testCase)
            testCase.verifyLessThan(testCase.RunTime, 120, "S1 on the model, s");
            testCase.gate("S1 model run time, s", testCase.RunTime, 120);
        end

        function marginsExceedTenTimesTheOracleDifference(testCase)
            % name, gate, side (1 upper limit, -1 lower limit): every S1 gate except the wall time.
            gates = {"xy_settle_s", 9, 1; "xy_overshoot_pct", 20, 1; "z_settle_s", 5.2, 1; "z_overshoot_pct", 5, 1; ...
                "contact_vz_m_s", 0.8, 1; "landed_after_s", 4, 1; "hold_min", 0.05, -1; "hold_max", 0.95, 1; "saturated_pct", 5, 1};
            text = "S1 metric: model, run_loop, difference, margin";
            for k = 1:size(gates, 1)
                a = testCase.Flight.(gates{k, 1});
                b = testCase.Oracle.(gates{k, 1});
                margin = gates{k, 3} * (gates{k, 2} - a);
                text(end + 1) = sprintf("%s: %.9g, %.9g, %.3g, %.4g", gates{k, 1}, a, b, abs(a - b), margin); %#ok<AGROW>
                testCase.verifyGreaterThanOrEqual(margin, 10 * abs(a - b), gates{k, 1});
            end
            testCase.log(1, join(text, newline));
        end

        function rollStep(testCase)
            testCase.attitudeStep("S2 roll", 1, 4, [0.5 10 1.1 0.1 0.5]);
        end

        function pitchStep(testCase)
            testCase.attitudeStep("S3 pitch", 2, 4, [0.5 10 1.1 0.1 0.5]);
        end

        function yawStep(testCase)
            % Rise, overshoot and settle: 1.3 x the prediction on #57, see the header.
            testCase.attitudeStep("S4 yaw", 3, firstFlightAcceptanceTest.YawStepDuration, [0.6 53 6.4 0.2 0.5]);
        end

        function trimHover(testCase)
            % S5: exact hover thrust, attitude loop closed, position loop open, from t = 0.
            sc = scenario_trim_hover().scenario_trim_hover;
            cfg = firstFlightAcceptanceTest.airConfig(sc);
            log = run_loop(cfg);
            m = eval.hoverMetrics(log.time_s, log.state, sc.position_ned_m, [1; 0; 0; 0], [0 sc.duration_s]);
            testCase.verifyEqual(sc.duration_s, 30);
            testCase.gate("S5 position error, m", m.position_error_max_m, 1e-3);
            testCase.gate("S5 attitude error, rad (0.05 deg)", m.attitude_error_max_rad, frames.degToRad(0.05));
        end

        function impulseRecovery(testCase)
            % S6: force and torque impulse in position hold; size, duration and predicted peak (48 mm) from #57.
            sc = scenario_impulse().scenario_impulse;
            cfg = firstFlightAcceptanceTest.airConfig(sc);
            cfg.position_control = true;
            cfg.position_sp = sc.position_ned_m;
            cfg.external_wrench_events = struct("start_s", sc.impulse_start_s, "duration_s", sc.impulse_duration_s, ...
                "force_frd_n", sc.force_frd_n, "torque_frd_nm", sc.torque_frd_nm);
            log = run_loop(cfg);
            finish = sc.impulse_start_s + sc.impulse_duration_s;
            largest = @(window) eval.hoverMetrics(log.time_s, log.state, sc.position_ned_m, [1; 0; 0; 0], window).position_error_max_m;
            peak = largest([sc.impulse_start_s, sc.duration_s]);
            distance = vecnorm(log.state(:, 1:3) - sc.position_ned_m', 2, 2);
            testCase.log(1, sprintf("S6 peak deviation %.4g m (predicted 0.048), last above 0.01 m %.4g s after the impulse", ...
                peak, max([-Inf; log.time_s(distance > 0.01 & log.time_s >= sc.impulse_start_s)]) - finish));
            testCase.verifyLessThanOrEqual(largest([sc.impulse_start_s - 5, sc.impulse_start_s]), 1e-3, "quiet before the impulse");
            testCase.verifyEqual(peak, 0.048, "RelTol", 0.3, "the impulse disturbs the hover as predicted");
            testCase.gate("S6 deviation from 5 s after the impulse on, m", largest([finish + 5, sc.duration_s]), 0.01);
        end
    end

    methods (Access = private)
        function gate(testCase, name, value, limit, side)
            % value <= limit (or >= limit for side "above"); logs measured value, threshold and margin.
            if nargin < 5
                testCase.verifyLessThanOrEqual(value, limit, name);
                margin = limit - value;
            else
                testCase.verifyGreaterThanOrEqual(value, limit, name + " (" + side + ")");
                margin = value - limit;
            end
            testCase.log(1, sprintf("GATE %s: measured %.6g, threshold %g, margin %.4g", name, value, limit, margin));
        end

        function attitudeStep(testCase, name, axis, duration, limits)
            % limits: rise s, overshoot %, settle s, steady-state error deg, cross-axis deg.
            [log, angles] = loopAttitudeStepTest.attitudeStep(axis, 10, duration);
            m = eval.stepMetrics(log.time_s, angles(:, axis), loopAttitudeStepTest.StepTime);
            testCase.gate(name + " rise, s", m.rise_s, limits(1));
            testCase.gate(name + " overshoot, %", m.overshoot_pct, limits(2));
            testCase.gate(name + " settle, s", m.settle_s, limits(3));
            testCase.gate(name + " steady-state error, deg", abs(m.steady_state - 10), limits(4));
            testCase.gate(name + " cross-axis, deg", max(abs(angles(:, setdiff(1:3, axis))), [], "all"), limits(5));
            testCase.log(1, sprintf("%s altitude change %.4g m (reported, not gated; thrust held at hover)", name, ...
                max(abs(log.state(:, 3) - log.state(1, 3)))));
        end
    end

    methods (Static, Access = private)
        function cfg = airConfig(sc)
            % Level at rest at the scenario position, rotors at hover speed.
            cfg = struct("duration_s", sc.duration_s, "profile", "x500_corrected", ...
                "initial_state", [sc.position_ned_m; 0; 0; 0; 1; 0; 0; 0; 0; 0; 0], ...
                "thrust_sp", [0; 0; -loopAttitudeStepTest.hoverThrust("x500_corrected")], "attitude_control", true);
        end

        function m = flightMetrics(cfg, log, landedTime, landed)
            % The S1 metrics of a model or run_loop log.
            sc = cfg.flight_sequence;
            home = cfg.initial_state(1:3);
            t = log.time_s;
            north = eval.stepMetrics(t, log.state(:, 1) - home(1) - sc.offset_m(1, 1), sc.phase_end_s(1), sc.phase_end_s(2));
            up = eval.stepMetrics(t, home(3) + sc.offset_m(3, 2) - log.state(:, 3), sc.phase_end_s(2), sc.phase_end_s(3));
            down = eval.touchdownMetrics(t, log.state, ground_contact_params().ground_contact_params, sc.phase_end_s(1), ...
                landedTime, landed);
            motor = motor_params().motor_params;
            command = (log.motor_cmd_rad_s - motor.SIM_GZ_EC_MIN) / (motor.SIM_GZ_EC_MAX - motor.SIM_GZ_EC_MIN);
            takeoff = landedTime(find(~landed, 1));   % in flight from takeoff detected to the first contact
            hold = false(size(t));
            for finish = sc.phase_end_s
                hold = hold | (t >= finish - firstFlightAcceptanceTest.Hold & t < finish);
            end
            motors = eval.saturationMetrics(command, t >= takeoff & t < down.contact_s, hold);
            m = struct("xy_final_m", north.steady_state, "xy_settle_s", north.settle_s, "xy_overshoot_pct", north.overshoot_pct, ...
                "z_final_m", up.steady_state, "z_settle_s", up.settle_s, "z_overshoot_pct", up.overshoot_pct, ...
                "contact_s", down.contact_s, "contact_vz_m_s", down.contact_vz_m_s, "landed_after_s", down.landed_after_s, ...
                "hold_min", motors.hold_min, "hold_max", motors.hold_max, "saturated_pct", motors.saturated_pct, "end_s", t(end));
        end
    end
end
