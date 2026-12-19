classdef loopRateHoldTest < matlab.unittest.TestCase
    % Closed loop of plant, motors, allocation and rate control (issue #52, tools/run_loop.m): in the air at hover
    % thrust with a zero rate setpoint, an initial body rate decays and the motors stay inside their range.
    % The loop runs the same step functions as the model will, at 4 kHz (plant, motors) and 500 Hz (estimator, rate control,
    % allocation, output stage), with a one-sample (2 ms) command delay.

    methods (TestClassSetup)
        function addFolders(testCase)
            root = fileparts(fileparts(mfilename("fullpath")));
            for folder = ["src", "tools", "config/vehicle", "config/alloc", "config/ctrl", "config/estimator", "config/profiles"]
                testCase.applyFixture(matlab.unittest.fixtures.PathFixture(fullfile(root, folder)));
            end
        end
    end

    methods (Test)
        function initialRatesDecay(testCase)
            % Issue #52 asked for < 0.01 rad/s on all axes within 1 s. With the PX4 defaults on this plant that is impossible: the
            % PI integrator leaves a slow closed-loop pole (roll: s^2 + 26.4 s + 35.2, slow pole -1.5 1/s) and yaw has a slow
            % pole from I/P and low yaw authority plus the 2 Hz torque filter (roll -0.011, yaw -0.023 at 1 s). The Owner replaced
            % the rule (2026-12-19): from 1 s on all axes < 0.05 rad/s, from 2 s on roll and pitch < 0.01, from 4 s on all < 0.01.
            log = run_loop(loopRateHoldTest.cfg(5, [0.5; -0.3; 0.2]));
            testCase.verifyEqual(log.time_s(2) - log.time_s(1), 0.00025, "AbsTol", 1e-15, "logged at 4 kHz");
            testCase.verifyEqual(size(log.state), [20001 13]);
            rates = abs(log.state(:, 11:13));
            testCase.verifyLessThan(max(rates(log.time_s >= 1, :), [], "all"), 0.05, "all axes from 1 s");
            testCase.verifyLessThan(max(rates(log.time_s >= 2, 1:2), [], "all"), 0.01, "roll and pitch from 2 s");
            testCase.verifyLessThan(max(rates(log.time_s >= 4, :), [], "all"), 0.01, "every axis from 4 s");
            testCase.verifyLessThan(max(rates(log.time_s >= 0.1, :), [], "all"), 0.2, "the fast mode: below the initial 0.5 within 0.1 s");
        end

        function motorsStayInsideTheirRangeAndNeverSaturate(testCase)
            log = run_loop(loopRateHoldTest.cfg(1, [0.5; -0.3; 0.2]));
            testCase.verifyGreaterThan(min(log.motor_cmd_rad_s, [], "all"), 150, "above SIM_GZ_EC_MIN: no motor at the lower limit");
            testCase.verifyLessThan(max(log.motor_cmd_rad_s, [], "all"), 1000, "below SIM_GZ_EC_MAX");
            testCase.verifyTrue(all(log.torque_setpoint_achieved), "the allocator always achieves the torque");
        end

        function atRestAtHoverTheStateStaysPut(testCase)
            % No initial rate, level, thrust equal to the weight (hover command 0.5963 of x500_corrected): rates stay below
            % 1e-6 rad/s, the vehicle stays level and the vertical speed stays under 1 mm/s.
            log = run_loop(loopRateHoldTest.cfg(0.5, zeros(3, 1)));
            testCase.verifyLessThan(max(abs(log.state(:, 11:13)), [], "all"), 1e-6);
            testCase.verifyLessThan(max(abs(log.state(:, 4:6)), [], "all"), 1e-3, "no drift: thrust equals the weight");
            testCase.verifyEqual(log.state(end, 7:10), [1 0 0 0], "AbsTol", 1e-9);
        end

        function ratesFollowASetpoint(testCase)
            cfg = loopRateHoldTest.cfg(1, zeros(3, 1));
            cfg.rates_sp_rad_s = [0.3; -0.2; 0];
            log = run_loop(cfg);
            testCase.verifyEqual(log.state(end, 11:12).', [0.3; -0.2], "AbsTol", 0.03, "roll and pitch rates reach the setpoint");
            cfg = loopRateHoldTest.cfg(4, zeros(3, 1));
            cfg.rates_sp_rad_s = [0; 0; 0.2];
            log = run_loop(cfg);
            testCase.verifyEqual(log.state(end, 13), 0.2, "AbsTol", 0.02, "yaw rate follows more slowly (4 s)");
        end

        function sameConfigGivesBitIdenticalLogs(testCase)
            a = run_loop(loopRateHoldTest.cfg(0.2, [0.5; -0.3; 0.2]));
            b = run_loop(loopRateHoldTest.cfg(0.2, [0.5; -0.3; 0.2]));
            testCase.verifyEqual(a.state, b.state);
            testCase.verifyEqual(a.control, b.control);
        end

        function tenSecondsOfFlightRunInUnderThirtySeconds(testCase)
            cfg = loopRateHoldTest.cfg(10, [0.5; -0.3; 0.2]);
            tic; log = run_loop(cfg); elapsed = toc;
            testCase.verifyEqual(size(log.state, 1), 40001);
            testCase.verifyLessThan(elapsed, 30, "wall time of 10 s of simulated flight");
        end

        function badConfigIsRejected(testCase)
            cfg = loopRateHoldTest.cfg(1, zeros(3, 1));
            bad = cfg; bad.duration_s = 0.0013;   % not a multiple of the 2 ms controller period
            testCase.verifyError(@() run_loop(bad), "loop:config");
            bad = cfg; bad.duration_s = -1;
            testCase.verifyError(@() run_loop(bad), "loop:config");
            bad = cfg; bad.initial_state = zeros(12, 1);
            testCase.verifyError(@() run_loop(bad), "loop:config");
            bad = cfg; bad.thrust_sp = [0; 0];
            testCase.verifyError(@() run_loop(bad), "loop:config");
            bad = cfg; bad.duration_s = "1";
            testCase.verifyError(@() run_loop(bad), "loop:config");
            bad = cfg; bad.duration_s = [1 2];
            testCase.verifyError(@() run_loop(bad), "loop:config");
            bad = cfg; bad.profile = "disp";
            testCase.verifyError(@() run_loop(bad), "loop:config");
            bad = cfg; bad.rates_sp_rad_s = [0; 0; NaN];
            testCase.verifyError(@() run_loop(bad), "loop:config");
            bad = cfg; bad.initial_state = complex(zeros(13, 1), 1);
            testCase.verifyError(@() run_loop(bad), "loop:config");
            testCase.verifyError(@() run_loop(rmfield(cfg, "duration_s")), "loop:config");
        end
    end

    methods (Static, Access = private)
        function r = at(log, t)
            % Body rates (3x1) at time t.
            r = log.state(round(t / 0.00025) + 1, 11:13)';
        end

        function cfg = cfg(duration, rates0)
            % In the air (no contact) at 10 m, level, hover thrust of the x500_corrected profile (MPC_THR_HOVER 0.59).
            cfg = struct("duration_s", duration, "profile", "x500_corrected", ...
                "initial_state", [0; 0; -10; 0; 0; 0; 1; 0; 0; 0; rates0], ...
                "rates_sp_rad_s", zeros(3, 1), "thrust_sp", [0; 0; -0.5963]);
        end
    end
end
