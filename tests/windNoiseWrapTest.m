classdef windNoiseWrapTest < matlab.unittest.TestCase
    % The wind noise column wraps around after the last one, so a flight with stop time inf does not run out of the table (#260).

    methods (TestClassSetup)
        function setUp(testCase)
            root = string(fileparts(fileparts(mfilename("fullpath"))));
            for folder = ["src", "tools", "config", "config/vehicle", "config/alloc", "config/ctrl", "config/estimator", ...
                    "config/profiles", "config/env", "config/power"]
                testCase.applyFixture(matlab.unittest.fixtures.PathFixture(fullfile(root, folder)));
            end
        end
    end

    methods (Static)
        function eta = column(call, t, p, k) %#ok<INUSD>
            % The expression of the wind_noise row, evaluated for one simulated time as the block does.
            time_inner_loop_s = t; %#ok<NASGU>
            eta = eval(call);
        end
    end

    methods (Test)
        function tableRepeatsWithoutEnd(testCase)
            [p, ~, ~, k] = models.firstFlightSetup();
            schedule = models.firstFlightSchedule();
            call = char(schedule([schedule.block] == "wind_noise").call);
            table = k.wind_white_noise;
            n = size(table, 2);
            testCase.assertEqual(n, round(60 / p.dt1) + 1, "one minute of columns (the default flight is 45 s)");
            for t = [0, p.dt1, 12.345, 45, 59.999, 60]
                testCase.verifyEqual(windNoiseWrapTest.column(call, t, p, k), table(:, round(t / p.dt1) + 1), ...
                    "the first minute is the old expression bit for bit, t = " + t);
            end
            for t = [60 + p.dt1, 60 + 12.345, 120, 3600, 3 * 3600 + 0.5]   % past the table: back at the start, never an index error
                testCase.verifyEqual(windNoiseWrapTest.column(call, t, p, k), table(:, mod(round(t / p.dt1), n) + 1), "t = " + t);
            end
            testCase.verifyEqual(windNoiseWrapTest.column(call, 60 + p.dt1, p, k), table(:, 1), "one tick after the last column: the first");
        end
    end
end
