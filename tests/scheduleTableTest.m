classdef scheduleTableTest < matlab.unittest.TestCase
    % The schedule table (models.firstFlightSchedule, ADR-0006 D48) drives both tools/run_loop.m and the model.

    methods (TestClassSetup)
        function setUp(testCase)
            root = string(fileparts(fileparts(mfilename("fullpath"))));
            for folder = ["src", "tools", "tests", "config", "config/vehicle", "config/alloc", "config/ctrl", ...
                    "config/estimator", "config/profiles", "config/env", "config/power"]
                testCase.applyFixture(matlab.unittest.fixtures.PathFixture(fullfile(root, folder)));
            end
            cache = testCase.applyFixture(matlab.unittest.fixtures.TemporaryFolderFixture);
            previous = Simulink.fileGenControl("getConfig");
            Simulink.fileGenControl("set", "CacheFolder", cache.Folder, "CodeGenFolder", cache.Folder);
            testCase.addTeardown(@() Simulink.fileGenControl("set", "CacheFolder", previous.CacheFolder, ...
                "CodeGenFolder", previous.CodeGenFolder));
        end
    end

    methods (Static)
        function [control, achieved, sat_pos, sat_neg, unallocated_torque, unallocated_thrust] = allocatorWithYawFlags(torque_sp, thrust_sp, p, pos, neg)
            % Called from a changed row of the table (public, because run_loop evaluates the call).
            [control, achieved, ~, ~, unallocated_torque, unallocated_thrust] = models.controlAllocatorStep(torque_sp, thrust_sp, p.M, p.alloc);
            sat_pos = [false; false; pos];
            sat_neg = [false; false; neg];
        end
    end

    methods (Static)
        function log = withYawFlags(cfg, pos, neg)
            schedule = models.firstFlightSchedule();
            row = [schedule.block] == "control_allocator";
            schedule(row).call = "scheduleTableTest.allocatorWithYawFlags(torque_sp, thrust_sp, p, " + pos + ", " + neg + ")";
            log = run_loop(cfg, schedule);
        end

        function cfg = air(duration)
            % Level at rest 10 m up, attitude loop closed.
            cfg = struct("duration_s", duration, "profile", "x500_corrected", ...
                "initial_state", [0; 0; -10; 0; 0; 0; 1; 0; 0; 0; 0; 0; 0], "attitude_control", true, ...
                "thrust_sp", [0; 0; -loopAttitudeStepTest.hoverThrust("x500_corrected")]);
        end

        function file = copyWithChangedStep(folder)
            % A copy of the committed model in folder with 2 * p.dt0 for p.dt0 in the code of motor_mechanical.
            root = fileparts(fileparts(mfilename("fullpath")));
            name = "uav_first_flight";
            bdclose(name);
            file = fullfile(folder, name + ".slx");
            copyfile(fullfile(root, "models", name + ".slx"), file);
            load_system(file);
            charts = sfroot().find("-isa", "Stateflow.EMChart");
            block = name + models.pagePath("/vehicle/g0/rotor_group/motor_mechanical") + "/";
            charts = charts(startsWith(string({charts.Path}) + "/", block));
            changed = 0;
            for chart = reshape(charts, 1, [])
                if contains(string(chart.Script), "p.dt0")
                    chart.Script = char(replace(string(chart.Script), "p.dt0", "2 * p.dt0"));
                    changed = changed + 1;
                end
            end
            assert(changed > 0, "scheduleTableTest:copy", "no p.dt0 in the code of motor_mechanical");
            save_system(name, file);
            bdclose(name);
        end

        function schedule = swapped(first, second)
            schedule = models.firstFlightSchedule();
            a = find([schedule.block] == first);
            b = find([schedule.block] == second);
            schedule([a, b]) = schedule([b, a]);
        end
    end

    methods (Test)
        function rowsAreWellFormed(testCase)
            rows = models.firstFlightSchedule();
            testCase.verifyNumElements(unique([rows.block]), numel(rows), "unique block names");
            testCase.verifyTrue(all(ismember([rows.kind], ["function", "delay", "clock", "constant"])));
            made = strings(1, 0);
            for row = rows, made = [made, row.outputs(:, 1)']; end %#ok<AGROW>
            for row = rows
                testCase.verifyTrue(all(ismember(extractBefore(row.inputs + ":", ":"), made)), row.block + ": inputs exist");
                testCase.verifyTrue(row.kind == "constant" || contains(row.scope, "/g" + digitsPattern(1)), row.block);
                testCase.verifyEqual(row.condition == "", row.fallback == "", row.block);
            end
            % Every state starts from a call that reads p and k alone; only the shaft speed and angle start from ic (ADR-0008 I7, #276).
            withState = rows([rows.state] ~= "");
            named = withState(~contains([withState.state], "("));
            testCase.verifyEqual([named.block, named.state], ["motor_mechanical", "rotor"]);
            called = withState(contains([withState.state], "("));
            testCase.verifyEmpty(regexp(join([called.state], " "), "(?<![\w.])ic(?!\w)", "match"));
            testCase.verifyEmpty(regexp(join([rows([rows.kind] ~= "delay").call, rows.fallback], " "), "(?<![\w.])ic(?!\w)", "match"));
            levels = [rows([rows.level] ~= "").level];
            parts = regexp(levels, "\w+$", "match", "once");
            testCase.verifyEqual(unique(parts'), sort(string(fieldnames(variant_sets().x500_L0))), "every swappable part has a row");
            testCase.verifyEqual([rows(endsWith([rows.level], ".motor")).block], ["motor_electrical", "motor_mechanical"], ...
                "the only part with two rows");
            p = models.firstFlightSetup();
            for name = levels
                at = cellstr(split(name, "."));
                testCase.verifyClass(getfield(p, at{:}), class(variant_sets().x500_L0.(at{end})), name);
            end
        end

        function wrongOrderIsRejected(testCase)
            % Simulink sorts the blocks by their lines; run_loop follows the rows, so a row must not read a later one.
            cfg = scheduleTableTest.air(0.01);
            for pair = ["mc_rate_control", "control_allocator"; "mc_att_control", "mc_rate_control"; ...
                    "esc", "motor_electrical"; "estimator", "mc_pos_control"]'
                testCase.verifyError(@() run_loop(cfg, scheduleTableTest.swapped(pair(1), pair(2))), "run_loop:order", ...
                    pair(1) + " and " + pair(2));
            end
            % The 4 ms timeline replaces the setpoint of the 20 ms row, so it must come before its reader too.
            testCase.verifyError(@() run_loop(cfg, scheduleTableTest.swapped("attitude_timeline", "mc_att_control")), ...
                "run_loop:order");
            % A slower row may not read a G0 row of the same instant, wherever the row stands.
            schedule = models.firstFlightSchedule();
            row = [schedule.block] == "truth_publisher";
            schedule(row).inputs = replace(schedule(row).inputs, "force_frd_n_prev", "force_frd_n");
            testCase.verifyError(@() run_loop(cfg, schedule), "run_loop:order");
        end

        function secondWriterIsRejected(testCase)
            cfg = scheduleTableTest.air(0.01);
            schedule = models.firstFlightSchedule();
            row = [schedule.block] == "control_allocator";
            schedule(row).outputs(schedule(row).outputs(:, 1) == "unallocated_torque", 1) = "rate_landed";
            testCase.verifyError(@() run_loop(cfg, schedule), "run_loop:writer");
            % The row that replaces a value outside the model comes after the row that makes it.
            testCase.verifyError(@() run_loop(cfg, scheduleTableTest.swapped("mc_pos_control", "attitude_timeline")), ...
                "run_loop:writer");
        end

        function eventActsAtItsStep(testCase)
            % A wrench from 10 ms (step 40) on: the state of step 40 is still the same, the next one is not.
            cfg = scheduleTableTest.air(0.02);
            before = run_loop(cfg);
            cfg.external_wrench_events = struct("start_s", 0.01, "duration_s", 0.005, "force_frd_n", [1; 0; 0], ...
                "torque_frd_nm", zeros(3, 1));
            log = run_loop(cfg);
            testCase.verifyEqual(log.state(1:41, :), before.state(1:41, :));
            testCase.verifyGreaterThan(log.state(42, 4), before.state(42, 4));
        end

        function saturationFlagsReachTheirInputs(testCase)
            % The yaw error keeps the sign of the setpoint, so only the flag of that sign stops the yaw integral.
            cfg = rmfield(scheduleTableTest.air(0.1), "attitude_control");
            for way = [1 -1]
                cfg.rates_sp_rad_s = [0; 0; way];
                stopped = scheduleTableTest.withYawFlags(cfg, way > 0, way < 0);
                runs = scheduleTableTest.withYawFlags(cfg, way < 0, way > 0);
                both = scheduleTableTest.withYawFlags(cfg, true, true);
                none = scheduleTableTest.withYawFlags(cfg, false, false);
                testCase.verifyEqual(stopped.torque_sp, both.torque_sp, "integral stopped");
                testCase.verifyEqual(runs.torque_sp, none.torque_sp, "integral runs");
                testCase.verifyGreaterThan(way * runs.torque_sp(end, 3), way * stopped.torque_sp(end, 3));
            end
        end

        function everyRowOfTheModelHasNoSwitch(testCase)
            rows = models.firstFlightSchedule();
            testCase.verifyEqual([rows(~[rows.inModel]).block], "attitude_timeline", "the only row that is not in the model");
            testCase.verifyTrue(all([rows([rows.inModel]).enabled] == ""));
        end

        function truthTopicsReachOnlyTheEstimator(testCase)
            % ADR-0001 D10: the text scan of check allows this file, so the rows are checked here.
            for row = models.firstFlightSchedule()
                testCase.verifyEqual(any(contains(row.outputs(:, 1), "_groundtruth")), row.block == "truth_publisher", row.block);
                testCase.verifyEqual(any(contains(row.inputs, "_groundtruth")), row.block == "estimator", row.block);
                if ~ismember(row.block, ["truth_publisher", "estimator"])
                    testCase.verifyFalse(contains(row.call + row.fallback, "_groundtruth"), row.block);
                end
            end
        end

        function rateControlAloneKeepsTheRateSetpoint(testCase)
            % Without attitude control the row mc_att_control gives the initial rate setpoint at every tick.
            cfg = rmfield(scheduleTableTest.air(0.1), "attitude_control");
            cfg.rates_sp_rad_s = [0.2; 0; 0];
            log = run_loop(cfg);
            testCase.verifyEqual(log.rates_sp, repmat([0.2 0 0], numel(log.time_s), 1));
        end

        function aChangedRowChangesLoopAndModel(testCase)
            % Twice the motor step in the table and in a copy of the model: both logs change, and by the same amount (classes 1a and 1b).
            cfg = scheduleTableTest.air(0.2);
            cfg.attitude_sp_times_s = [0 0.02];
            cfg.attitude_sp_q = [[1; 0; 0; 0], frames.quatFromRotationVector([0.17; 0; 0])];
            schedule = models.firstFlightSchedule();
            row = [schedule.block] == "motor_mechanical";
            changed = replace(schedule(row).call, "p.dt0", "2 * p.dt0");
            testCase.assertNotEqual(changed, schedule(row).call);
            schedule(row).call = changed;

            folder = testCase.applyFixture(matlab.unittest.fixtures.TemporaryFolderFixture).Folder;
            testCase.addTeardown(@() bdclose("uav_first_flight"));
            file = scheduleTableTest.copyWithChangedStep(folder);
            a = run_loop(cfg, schedule);
            b = run_flight(cfg, file);
            before = run_loop(cfg);
            testCase.verifyGreaterThan(max(abs(a.rotor_speed_rad_s - before.rotor_speed_rad_s), [], "all"), 0.1);
            testCase.verifyEqual(b.state(:, 1:3), a.state(:, 1:3), "AbsTol", 1e-6);
            testCase.verifyEqual(b.motor_cmd_rad_s, a.motor_cmd_rad_s, "AbsTol", 3e-7);
            testCase.verifyEqual(b.rotor_speed_rad_s, a.rotor_speed_rad_s, "AbsTol", 3e-7);
        end
    end
end
