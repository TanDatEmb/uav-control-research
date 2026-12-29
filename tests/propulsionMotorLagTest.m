classdef propulsionMotorLagTest < matlab.unittest.TestCase
    % Motor values with a lag of 35 ms (config/vehicle/motor_params_lag_35ms.m) and the command delay (issue #353).

    properties (Constant)
        Dt = 0.00025;
        Hover = 769.4304;   % rad/s, sqrt(m g / (4 k_F)) of the x500, typed
    end

    properties (TestParameter)
        step = struct("up", 10, "down", -10);              % rad/s, a small step around hover
        bigStep = struct("up", [300 900], "down", [900 300]);   % rad/s
        delay_s = struct("one_step", 0.00025, "ms2", 0.002, "ms10", 0.010);
        badDelay = struct("negative", -0.001, "tooLong", 0.01025, "offTheGrid", 0.0001, "nan", NaN, "infinite", Inf, "vector", [0 0.001]);
    end

    methods (TestClassSetup)
        function addFolders(testCase)
            root = fileparts(fileparts(mfilename("fullpath")));
            for folder = ["src", "tools", "tests", "config", "config/vehicle", "config/alloc", "config/ctrl", "config/estimator", ...
                    "config/profiles", "config/env", "config/power"]
                testCase.applyFixture(matlab.unittest.fixtures.PathFixture(fullfile(root, folder)));
            end
        end
    end

    methods (Test)
        function onlyTheMotorLagDiffersFromTheDefault(testCase)
            a = rotor_params();
            b = rotor_params("motor_params_lag_35ms");
            testCase.verifyEqual(b.p_rotor, a.p_rotor);
            pa = a.p_propulsion;
            pb = b.p_propulsion;
            testCase.verifyEqual([pa.time_constant_up_s, pa.time_constant_down_s, pa.command_delay_s], [0.0125, 0.025, 0]);
            testCase.verifyEqual([pb.time_constant_up_s, pb.time_constant_down_s, pb.command_delay_s], [0.035, 0.035, 0]);
            testCase.verifyEqual([pa.motor.winding_resistance_ohm, pb.motor.winding_resistance_ohm], [0.10, 0.16]);
            testCase.verifyEqual([pb.motor_thrust_coeff_n_s2, pb.rotor_moment_coeff_nm_s2 / pb.motor_thrust_coeff_n_s2, pb.SIM_GZ_EC_MAX], ...
                [8.54858e-6, 0.016, 1000], "RelTol", 1e-14, "thrust constant, moment ratio, highest speed");
            lag = ["time_constant_up_s", "time_constant_down_s", "motor"];
            testCase.verifyEqual(rmfield(pb, lag), rmfield(pa, lag));
            lag = ["winding_resistance_ohm", "governor_kp", "governor_ki"];
            testCase.verifyEqual(rmfield(pb.motor, lag), rmfield(pa.motor, lag));
            testCase.verifyGreaterThan(pb.motor.governor_kp, 0, "the ESC still has a part in the time constant");
            range = ["SIM_GZ_EC_MIN", "SIM_GZ_EC_MAX", "SIM_GZ_EC_DIS"];
            for name = range
                testCase.verifyEqual(motor_params_lag_35ms().motor_params_lag_35ms.(name), motor_params().motor_params.(name), name);
            end
        end

        function levelZeroReaches63PercentAfter35Ms(testCase, bigStep)
            [t, ~] = propulsionMotorLagTest.timeTo63(bigStep(1), bigStep(2), false);
            testCase.verifyEqual(t, 0.035, "AbsTol", testCase.Dt * (1 + 1e-9));
        end

        function levelOneReaches63PercentAfter35Ms(testCase, step)
            % 2 %: decided by the Owner in PR #366 (issue #353 proposed 10 %).
            [t, current, speed] = propulsionMotorLagTest.timeTo63(testCase.Hover, testCase.Hover + step, true);
            testCase.log(1, sprintf("L1, step %+g rad/s at hover: 63.2 %% after %.2f ms, current %.2f to %.2f A", ...
                step, 1000 * t, min(current), max(current)));
            testCase.verifyEqual(t, 0.035, "RelTol", 0.02);
            motor = rotor_params("motor_params_lag_35ms").p_propulsion.motor;
            testCase.verifyLessThan(max(current), 0.95 * motor.esc_current_max_a, "the current limit does not act");
            testCase.verifyGreaterThan(min(current), 0.5, "the motor does not coast");
            testCase.verifyEqual(speed(end), testCase.Hover + step, "AbsTol", 0.02 * abs(step), "settled");
            testCase.verifyLessThan(max(speed * sign(step)), (testCase.Hover + step) * sign(step) + 0.02 * abs(step), "overshoot below 2 %");
        end

        function theCommandArrivesAfterTheDelay(testCase, delay_s)
            p = struct("command_delay_s", delay_s);
            n = round(delay_s / testCase.Dt);
            s = propulsion.commandLinkStepInit(testCase.Dt);
            u = 500 + reshape(1:16 * 100, 16, 100);   % another value in every slot and step
            for k = 1:100
                [y, s] = propulsion.commandLinkStep(u(:, k), s, p, testCase.Dt);
                testCase.assertEqual(y, u(:, max(1, k - n)), "step " + k);   % before the start: the first command
            end
        end

        function noDelayIsTheCommandItself(testCase)
            s0 = propulsion.commandLinkStepInit(testCase.Dt);
            testCase.verifySize(s0.command_history_rad_s, [16 40]);
            u = [pi; -0; NaN; 1e3 / 3 * ones(13, 1)];
            [y, s] = propulsion.commandLinkStep(u, s0, struct("command_delay_s", 0), testCase.Dt);
            testCase.verifyEqual(num2hex(y), num2hex(u));
            testCase.verifyEqual(s, s0);
        end

        function aWrongDelayIsRejected(testCase, badDelay)
            s = propulsion.commandLinkStepInit(testCase.Dt);
            testCase.verifyError(@() propulsion.commandLinkStep(zeros(16, 1), s, struct("command_delay_s", badDelay), testCase.Dt), ...
                "propulsion:params");
            cfg = propulsionMotorLagTest.air();
            cfg.command_delay_s = badDelay;
            testCase.verifyTrue(any(propulsionMotorLagTest.errorOf(cfg) == ["propulsion:params", "loop:config"]));
        end

        function otherWrongInputsAreRejected(testCase)
            s = propulsion.commandLinkStepInit(testCase.Dt);
            testCase.verifyError(@() propulsion.commandLinkStep(zeros(12, 1), s, struct("command_delay_s", 0), testCase.Dt), ...
                "propulsion:input");
            for dt = [NaN, Inf, 0, -testCase.Dt, 2 * testCase.Dt]   % the last: another step than that of the state
                testCase.verifyError(@() propulsion.commandLinkStep(zeros(16, 1), s, struct("command_delay_s", 0), dt), "propulsion:input");
            end
            for bad = {[], struct("started", false), setfield(s, "started", 0), setfield(s, "command_history_rad_s", zeros(12, 40))} %#ok<SFLD>
                testCase.verifyError(@() propulsion.commandLinkStep(zeros(16, 1), bad{1}, struct("command_delay_s", 0), testCase.Dt), ...
                    "propulsion:input");
            end
            testCase.verifyError(@() propulsion.commandLinkStepInit(0.0003), "propulsion:input");
            for name = {"another_motor", ["motor_params", "another_motor"], string(missing), 1}
                testCase.verifyError(@() rotor_params(name{1}), "rotor_params:motor");
                cfg = propulsionMotorLagTest.air();
                cfg.motor_params = name{1};
                testCase.verifyEqual(propulsionMotorLagTest.errorOf(cfg), "loop:config");
            end
        end

        function theCfgChoosesTheMotor(testCase)
            cfg = propulsionMotorLagTest.air();
            standard = models.loopSetup(cfg);
            cfg.motor_params = "motor_params";
            cfg.command_delay_s = 0;
            testCase.verifyEqual(models.loopSetup(cfg), standard);
            cfg.motor_params = "motor_params_lag_35ms";
            cfg.command_delay_s = 0.004;
            p = models.loopSetup(cfg);
            expected = rotor_params("motor_params_lag_35ms").p_propulsion;
            expected.command_delay_s = 0.004;
            testCase.verifyEqual(p.propulsion, expected);
            testCase.verifyEqual(rmfield(p, "propulsion"), rmfield(standard, "propulsion"), "nothing else, so the controllers do not know it");
            cfg.motor_params = "motor_params_unknown";
            testCase.verifyEqual(propulsionMotorLagTest.errorOf(cfg), "loop:config");
        end

        function theDelayActsInTheLoop(testCase)
            % Attitude step at 20 ms. The rotor speeds are those of a lag of 35 ms written here, fed with the logged
            % commands of the same flight, delayed by 0 and by 40 steps. run_loop logs before the G0 step: the speed of row k
            % is the result of the command of row k - 1.
            cfg = propulsionMotorLagTest.air();
            cfg.motor_params = "motor_params_lag_35ms";
            absent = run_loop(cfg);
            cfg.command_delay_s = 0;
            zero = run_loop(cfg);
            testCase.verifyTrue(isequaln(zero, absent), "0 is bit-identical to a cfg without the field");
            cfg.command_delay_s = 0.010;
            late = run_loop(cfg);
            testCase.verifyGreaterThan(max(abs(diff(late.motor_cmd_rad_s(1:end - 41, :))), [], "all"), 1, "the command moves");
            testCase.verifyGreaterThan(max(abs(late.rotor_speed_rad_s - zero.rotor_speed_rad_s), [], "all"), 1, "the delay acts");
            for flight = {zero, 0; late, 40}'
                [log, n] = flight{:};
                w = log.rotor_speed_rad_s;
                for k = 2:height(w)
                    command = log.motor_cmd_rad_s(max(1, k - 1 - n), :);
                    w(k, :) = command + (w(k - 1, :) - command) * exp(-testCase.Dt / 0.035);
                end
                testCase.verifyEqual(log.rotor_speed_rad_s, w, "AbsTol", 1e-9, n + " steps");
            end
        end

        function theMexGivesTheMatlabResult(testCase)
            [licensed, why] = coder_license("matlab");
            testCase.assumeTrue(licensed, why);
            fixture = testCase.applyFixture(matlab.unittest.fixtures.TemporaryFolderFixture);
            testCase.applyFixture(matlab.unittest.fixtures.CurrentFolderFixture(fixture.Folder));
            p = struct("command_delay_s", 0);
            s0 = propulsion.commandLinkStepInit(testCase.Dt);
            codegen("-config:mex", "propulsion.commandLinkStep", "-args", {zeros(16, 1), s0, p, testCase.Dt}, "-o", "commandLinkStepMex");
            testCase.addTeardown(@() clear("commandLinkStepMex"));
            for delay = [0, 0.00025, 0.0035, 0.010]
                p.command_delay_s = delay;
                [sM, sC] = deal(s0);
                for k = 1:60
                    u = 700 + k + (1:16)' / 7;
                    [yM, sM] = propulsion.commandLinkStep(u, sM, p, testCase.Dt);
                    [yC, sC] = commandLinkStepMex(u, sC, p, testCase.Dt);
                    testCase.assertEqual(yC, yM);
                    testCase.assertEqual(sC, sM);
                end
                testCase.verifyEqual(yC(1), 700 + 60 - round(delay / testCase.Dt) + 1 / 7, "AbsTol", 1e-12);
            end
        end
    end

    methods (Static)
        function [t, current, speed] = timeTo63(from, to, levelOne)
            % s, time from the command until 63.2 % of the step (1 - 1/e), at the step grid; motor current of rotor 1.
            r = rotor_params("motor_params_lag_35ms");
            p = r.p_propulsion;
            if levelOne
                p.level.motor = propulsion.MotorModel.dcMotor;
                p.level.esc = propulsion.EscModel.governor;
            end
            dt = propulsionMotorLagTest.Dt;
            air = struct("air_velocity_frd_m_s", zeros(3, 1), "body_rates_rad_s", zeros(3, 1), "air_density_kg_m3", 1.225, ...
                "height_above_ground_m", 100);
            s = propulsion.rotorArrayStepInit(r.p_rotor, from);
            current = zeros(1, 800);
            speed = zeros(1, 800);
            for k = 1:800
                [~, telemetry, s] = propulsion.rotorArrayStep([to * ones(4, 1); zeros(12, 1)], s, air, struct("bus_voltage_v", 14.8), ...
                    r.p_rotor, p, dt);
                speed(k) = telemetry.rotor_speed_rad_s(1);
                current(k) = telemetry.motor_current_a(1);
            end
            t = dt * find((speed - from) / (to - from) >= 1 - exp(-1), 1);
        end

        function cfg = air()
            % Hover in the air with the attitude loop, 5 deg roll step at 20 ms.
            cfg = struct("duration_s", 0.1, "initial_state", [0; 0; -10; zeros(3, 1); 1; zeros(6, 1)], "thrust_sp", [0; 0; -0.5963], ...
                "attitude_control", true, "attitude_sp_times_s", [0 0.02], ...
                "attitude_sp_q", [[1; 0; 0; 0], [cosd(2.5); sind(2.5); 0; 0]]);
        end

        function id = errorOf(cfg)
            id = "none";
            try
                models.loopSetup(cfg);
            catch cause
                id = string(cause.identifier);
            end
        end
    end
end
