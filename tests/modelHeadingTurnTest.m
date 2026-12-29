classdef modelHeadingTurnTest < matlab.unittest.TestCase
    % models/uav_first_flight.slx flies config/scenario/mission_turns.m (issue #360): what loopHeadingTurnTest asks of
    % tools/run_loop.m, read from the signals of the model. Needs the project open.

    properties (TestParameter)
        gains = struct("px4", struct(), "draft", loopHeadingTurnTest.draft())
        motor = struct("standard", "motor_params", "lag35ms", "motor_params_lag_35ms")
    end

    methods (TestClassSetup)
        function setUp(testCase)
            root = fileparts(fileparts(mfilename("fullpath")));
            for folder = ["src", "tools", "tests", "config", "config/vehicle", "config/alloc", "config/ctrl", "config/estimator", ...
                    "config/profiles", "config/env", "config/power", "config/scenario"]
                testCase.applyFixture(matlab.unittest.fixtures.PathFixture(fullfile(root, folder)));
            end
            testCase.addTeardown(@() modelEquivalenceTest.close());
            modelEquivalenceTest.close();
        end
    end

    methods (Test)
        function smoothedTurnsKeepTheMotorsOffTheirLimits(testCase, gains, motor)
            cfg = loopHeadingTurnTest.config(gains, motor);
            log = run_flight(cfg);
            [heading, integral, control] = modelHeadingTurnTest.read(testCase, log, cfg);
            loopHeadingTurnTest.verifySetpoint(testCase, cfg.mission, heading);
            t = log.time_s(1:8:end);   % 500 Hz, the times of integral and control (asserted in read)
            result = loopHeadingTurnTest.measure(cfg.mission, t, log.state(1:8:end, 7:10), control, t, integral);
            loopHeadingTurnTest.verifyTurns(testCase, cfg.mission, result, t, logical(log.signals.torque_setpoint_achieved.Data));
            testCase.verifyFalse(logical(log.signals.actuator_armed.armed(end)), "ends disarmed");
        end
    end

    methods (Static, Access = private)
        function [heading, integral, control] = read(testCase, log, cfg)
            % The yaw integral is no signal of the model: ctrl.rateControl runs again on the logged inputs of its block, and must give
            % the logged torque.
            x = log.signals;
            sp = x.trajectory_setpoint;
            heading = [seconds(sp.Time), sp.yaw, sp.yawspeed];
            t = log.time_s(1:8:end);
            testCase.assertEqual(diff(t), repmat(0.002, numel(t) - 1, 1), "AbsTol", 1e-9);
            for name = ["torque_sp", "control", "vehicle_angular_velocity", "rate_landed", "torque_setpoint_achieved", "unallocated_torque"]
                testCase.assertEqual(seconds(x.(name).Time), t, "AbsTol", 1e-9, name + " at 500 Hz");
            end
            n = numel(t);
            at = @(s) interp1(seconds(s.Time), (1:height(s))', t + 1e-9, "previous", "extrap");   % row held at each 2 ms tick
            target = x.rates_sp.Data(at(x.rates_sp), :)';
            rates = x.vehicle_angular_velocity;
            armed = logical(x.actuator_armed.armed(at(x.actuator_armed)));
            landed = logical(x.rate_landed.Data);
            achieved = logical(x.torque_setpoint_achieved.Data);
            unallocated = x.unallocated_torque.Data';
            [~, ~, ~, k] = models.loopSetup(cfg);
            s = ctrl.rateControlInit(k.gains);
            integral = zeros(n, 1);
            torque = zeros(n, 3);
            [positive, negative] = deal(false(3, 1));
            for i = 1:n
                if ~armed(i), s = ctrl.rateControlResetIntegral(s); end
                [tau, s] = ctrl.rateControl(target(:, i), rates.xyz(i, :)', rates.xyz_derivative(i, :)', ~armed(i) || landed(i), ...
                    positive, negative, s, k.gains, 0.002);
                torque(i, :) = tau';
                integral(i) = s.rate_int(3);
                [positive, negative] = ctrl.saturationFlags(unallocated(:, i), achieved(i));
            end
            testCase.assertEqual(torque, x.torque_sp.Data, "AbsTol", 1e-12, "the same torque as the block");
            control = x.control.Data;
        end
    end
end
