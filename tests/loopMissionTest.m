classdef loopMissionTest < matlab.unittest.TestCase
    % The example mission in the closed loop (issue #319, tools/run_loop.m): position, velocity, attitude and acceleration
    % steps in one flight. Limits set before the first run from a model of one horizontal axis (point mass, tilt loop with
    % MC_ROLL_P 4 and a 0.06 s rate lag, PX4 position and velocity gains at 50 Hz), times 1.3; where docs/requirements.csv has
    % a limit for the same step, that one (roll FF-11 to 13, position FF-01 and FF-02).

    properties (Constant)
        % quantity, rise_s, overshoot_pct, settle_s, error_pct        predicted
        Limits = {"position", 1.5, 20, 9, 2; ...                     % 1.13 s, 17.6 %, 6.1 s, 0.6 %
            "velocity", 1.2, 11, 7, 6; ...                           % 0.84 s, 7.7 %, 5.4 s, 3.9 %
            "attitude", 0.5, 10, 1.1, 1; ...                         % 0.42 s, 0 %, 0.74 s, 0.1 %
            "acceleration", 0.6, 10, 1.1, 2};                        % 0.42 s, 0 %, 0.74 s, 0.1 %
    end

    methods (TestClassSetup)
        function addFolders(testCase)
            root = fileparts(fileparts(mfilename("fullpath")));
            for folder = ["src", "tools", "config", "config/vehicle", "config/alloc", "config/ctrl", "config/estimator", ...
                    "config/profiles", "config/env", "config/power", "config/scenario"]
                testCase.applyFixture(matlab.unittest.fixtures.PathFixture(fullfile(root, folder)));
            end
        end
    end

    methods (Test)
        function missionFliesFromTakeoffToDisarm(testCase)
            mission = mission_step_responses();
            log = run_loop(mission_config(mission));
            state = double(log.takeoff_state);
            testCase.verifyEqual(state([true; diff(state) ~= 0])', [1 2 4 5 3 1], "takeoff state sequence");
            testCase.verifyFalse(log.armed(end), "ends disarmed");
            testCase.verifyLessThan(abs(log.state(end, 3) - log.state(1, 3)), 0.05, "ends on the ground");
            testCase.verifyLessThan(norm(log.state(end, 1:2)), 0.1, "ends at home");

            m = eval.missionMetrics(mission, log);
            testCase.verifyEqual([m.quantity], ["position", "velocity", "attitude", "acceleration"]);
            for i = 1:numel(m)
                got = [m(i).rise_s, m(i).overshoot_pct, m(i).settle_s, m(i).error_pct];
                testCase.log(1, sprintf("%s step %.3f: rise %.3f s, overshoot %.2f %%, settling %.3f s, error %.2f %%", ...
                    m(i).quantity, m(i).step, got));
                testCase.verifyLessThanOrEqual(got, [loopMissionTest.Limits{i, 2:5}], m(i).quantity);
            end

            % Height stays near 5 m between the first settling and the landing, also with position control open.
            t = log.time_s;
            fly = t >= 15 & t < 80;
            height = log.state(1, 3) - log.state(fly, 3);
            testCase.log(1, sprintf("height %.3f to %.3f m; position error at the end of the smoothed way %.3f m", ...
                min(height), max(height), norm(log.state(find(t >= 80, 1), 1:2))));
            testCase.verifyLessThan(max(abs(height - 5)), 1);
            testCase.verifyLessThan(norm(log.state(find(t >= 80, 1), 1:2)), 0.1, "smoothed way arrives");
        end

        function holdHereStartsWithoutError(testCase)
            % At the first tick after an attitude segment the velocity setpoint is zero: no position error.
            mission = mission_step_responses();
            mission.duration_s = 12;
            seg = mission.segments([1, 5, 4]);
            [seg.start_s] = deal(0, 8, 10);
            mission.segments = seg;
            [log, events] = run_loop(mission_config(mission));
            at = find(log.time_s >= 10 - 1e-9, 1);
            testCase.verifyEqual(events.sequence_setpoint(at, 1:3), log.state(at, 1:3), "AbsTol", 1e-12);
            testCase.verifyEqual(log.vel_sp(at, :), zeros(1, 3), "AbsTol", 1e-12);
            testCase.verifyTrue(all(log.vel_sp(log.time_s >= 8 & log.time_s < 10 - 1e-9, :) == 0, "all"), "position control open");
        end

        function sameMissionIsBitIdentical(testCase)
            mission = mission_step_responses();
            mission.duration_s = 4;
            testCase.verifyEqual(run_loop(mission_config(mission)), run_loop(mission_config(mission)));
        end

        function everyMissionHasTheSameSizes(testCase)
            % Room for 64 segments, so another mission needs no build of the model (issue #354). The room is never flown.
            mission = mission_step_responses();
            [p, ~, ~, k] = models.loopSetup(mission_config(mission));
            table = ctrl.missionTable(mission.arm_time_s, mission.segments);
            n = numel(mission.segments);
            for name = setdiff(string(fieldnames(table))', "arm_time_s")
                testCase.verifySize(k.flight_sequence.(name), [size(table.(name), 1), 64], name);
                testCase.verifyEqual(k.flight_sequence.(name)(:, 1:n), table.(name), name);
            end
            testCase.verifyEqual(k.flight_sequence.arm_time_s, table.arm_time_s);
            testCase.verifyGreaterThan(k.flight_sequence.start_s(n + 1:end), 1e8);
            one = mission;
            one.segments = one.segments(1);
            [q, ~, ~, single] = models.loopSetup(mission_config(one));
            testCase.verifyEqual(q, p, "p does not depend on the segments");
            testCase.verifyEqual(structfun(@size, single.flight_sequence, "UniformOutput", false), ...
                structfun(@size, k.flight_sequence, "UniformOutput", false));
            for name = mission_names()
                [~, ~, ~, other] = models.loopSetup(mission_config(feval(name)));
                testCase.verifyEqual(structfun(@size, other.flight_sequence, "UniformOutput", false), ...
                    structfun(@size, k.flight_sequence, "UniformOutput", false), name);
                testCase.verifySize(other.wind_white_noise, size(k.wind_white_noise), name);
            end
            for count = [64 65]
                many = mission;
                many.segments = repmat(many.segments(1), 1, count);
                start = num2cell(0:count - 1);
                [many.segments.start_s] = start{:};
                if count == 64
                    [~, ~, ~, full] = models.loopSetup(mission_config(many));
                    testCase.verifyEqual(full.flight_sequence.start_s, 0:63);
                else
                    testCase.verifyError(@() models.loopSetup(mission_config(many)), "loop:config");
                end
            end
        end

        function missionReplacesTheFlightSequence(testCase)
            cfg = mission_config(mission_step_responses());
            bad = cfg;
            bad.flight_sequence = scenario_first_flight().scenario_first_flight;
            testCase.verifyError(@() run_loop(bad), "loop:config");
            bad = cfg;
            bad.position_control = false;
            testCase.verifyError(@() run_loop(bad), "loop:config");
            bad = cfg;
            bad.mission = rmfield(cfg.mission, "segments");
            testCase.verifyError(@() run_loop(bad), "loop:config");
            bad = cfg;
            bad.mission.segments(2).start_s = 15.001;   % between two ticks of 20 ms
            testCase.verifyError(@() run_loop(bad), "loop:config");
        end
    end
end
