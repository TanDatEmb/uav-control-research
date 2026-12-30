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
            n = size(k.wind_white_noise, 2);
            testCase.assertEqual(n, round(360 / p.dt1) + 1, "six minutes of columns (the default flight is 45 s)");
            k.wind_white_noise = [1; -1; 2] .* (1:n);   % the default wind is steady, its table all zeros: here every column is another one
            at = @(t) windNoiseWrapTest.column(call, t, p, k);
            for tick = [0, 1, 6172, n - 2, n - 1]
                testCase.verifyEqual(at(tick * p.dt1), k.wind_white_noise(:, tick + 1), "the first six minutes read column by column, tick " + tick);
            end
            testCase.verifyEqual(at(360 + p.dt1), [1; -1; 2], "one tick after the last column: the first");
            testCase.verifyEqual(at(360 + 2 * p.dt1), 2 * [1; -1; 2], "then the second");
            testCase.verifyEqual(at(361), round(1 / p.dt1) * [1; -1; 2], "one tick behind the seconds after one round");
            testCase.verifyEqual(at(2 * (360 + p.dt1)), [1; -1; 2], "the second round starts at the first column");
            testCase.verifySize(at(3 * 3600 + 0.5), [3 1], "three hours: never past the table");
        end
    end
end
