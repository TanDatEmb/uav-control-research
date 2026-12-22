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
        function cfg = air(duration)
            % Level at rest 10 m up, attitude loop closed.
            cfg = struct("duration_s", duration, "profile", "x500_corrected", ...
                "initial_state", [0; 0; -10; 0; 0; 0; 1; 0; 0; 0; 0; 0; 0], "attitude_control", true, ...
                "thrust_sp", [0; 0; -loopAttitudeStepTest.hoverThrust("x500_corrected")]);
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
        end

        function wrongOrderIsRejected(testCase)
            % Simulink sorts the blocks by their lines; run_loop follows the rows, so a row must not read a later one.
            cfg = scheduleTableTest.air(0.01);
            for pair = ["mc_rate_control", "control_allocator"; "mc_att_control", "mc_rate_control"; ...
                    "esc", "motor_electrical"; "estimator", "mc_pos_control"]'
                testCase.verifyError(@() run_loop(cfg, scheduleTableTest.swapped(pair(1), pair(2))), "run_loop:order", ...
                    pair(1) + " and " + pair(2));
            end
        end

        function aChangedRowChangesLoopAndModel(testCase)
            % Twice the motor step in the table: both logs change, and by the same amount (classes 1a and 1b).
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
            file = build_first_flight_model(folder, schedule);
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
