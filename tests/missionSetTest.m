classdef missionSetTest < matlab.unittest.TestCase
    % The flights that judge the control quality (issue #371): config/scenario/mission_*.m and tools/mission_config.m. The commands
    % are checked as data; short closed-loop flights show that a push, the wind and a mass error of a mission reach the vehicle.

    properties (Constant)
        Raw = ["mission_axis_steps", "mission_tilt_pulses", "mission_coupled", "mission_coupled_heavy", "mission_pushes", "mission_wind"]
    end

    properties (TestParameter)
        name = cellstr(missionSetTest.Raw)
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
        function theCommandsAreTheSameForEveryController(testCase, name)
            % Raw and from home: nothing depends on where the vehicle is or on a controller gain. models.loopSetup checks the rest.
            mission = feval(name);
            testCase.verifyTrue(ismember(name, mission_names()), "offered in Settings");
            testCase.verifyFalse(any([mission.segments.shaped]));
            testCase.verifyEqual(unique([mission.segments.origin]), "home");
            testCase.verifyWarningFree(@() models.loopSetup(mission_config(mission)));
            % It ends with a descent at MPC_LAND_SPEED that is long enough for its height, the landing and COM_DISARM_LAND.
            land = mission.segments(end);
            before = mission.segments(end - 1).position_m(3);
            testCase.verifyEqual(land.velocity_m_s(3), 0.7);
            testCase.verifyGreaterThan(mission.duration_s - land.start_s, -before / 0.7 + 4);
            % Measured windows are longer than the 2 s that eval.stepMetrics averages.
            lengths = diff([mission.segments.start_s, mission.duration_s]);
            measured = arrayfun(@(s) any(s.measure > 0), mission.segments);
            testCase.verifyGreaterThan(min([lengths(measured), Inf]), 4);
        end

        function everyAxisStepsSmallAndLargeBothWays(testCase)
            segments = mission_axis_steps().segments;
            small = [1 1 0.5 frames.degToRad(5)];
            large = [5 5 2 frames.degToRad(90)];
            for axis = 1:4
                i = find([segments.measure] == axis);
                value = @(k) [segments(k).position_m; segments(k).yaw_rad];
                steps = arrayfun(@(k) subsref(value(k) - value(k - 1), substruct("()", {axis})), i);
                expected = [small(axis) * [1 1 1 -1 -1 -1], large(axis) * [1 -1]];
                testCase.verifyEqual(sort(steps), sort(expected), "AbsTol", 1e-12, "axis " + axis);
                others = setdiff(1:4, axis);
                rest = value(1);
                for k = i
                    now = value(k);
                    testCase.verifyEqual(now(others), rest(others), "one axis at a time");
                end
            end
        end

        function tiltPulsesCancelAndCarryTheWeight(testCase)
            mission = mission_tilt_pulses();
            tilt = [mission.segments.attitude_rad];
            lengths = diff([mission.segments.start_s, mission.duration_s]);
            on = find(~isnan(tilt(1, :)));
            testCase.assertEqual(mod(numel(on), 3), 0);
            groups = reshape(on, 3, []);
            for g = groups
                testCase.verifyEqual(diff(g), [1; 1], "three in a row");
                testCase.verifyEqual(tilt(:, g(1)), -tilt(:, g(2)));
                testCase.verifyEqual(tilt(:, g(1)), tilt(:, g(3)));
                testCase.verifyEqual(lengths(g), lengths(g(1)) * [1 2 1], "AbsTol", 1e-9);
            end
            testCase.verifyEqual(sum(any(tilt(1:2, on) ~= 0, 1)), numel(on));
            % 10 deg of tilt: the thrust that mission_step_responses gives for it, to its four digits.
            ten = find(abs(vecnorm(tilt) - frames.degToRad(10)) < 1e-12, 1);
            testCase.verifyEqual(mission.segments(ten).thrust, 0.6054, "AbsTol", 5e-5);
            testCase.verifyLessThan(max([mission.segments(on).thrust]), 0.75);
        end

        function theHeavyFlightHasTheSameCommands(testCase)
            heavy = mission_coupled_heavy();
            testCase.verifyEqual(rmfield(heavy, ["mass_factor", "inertia_factor"]), mission_coupled());
            [p, ic] = models.loopSetup(mission_config(heavy));
            nominal = rigid_body_params().rigid_body_params;
            testCase.verifyEqual(p.mass_properties.mass_kg, 1.2 * nominal.mass_kg, "RelTol", 1e-15);
            testCase.verifyEqual(p.mass_properties.inertia_kg_m2, 1.2 * nominal.inertia_kg_m2, "RelTol", 1e-15);
            light = models.loopSetup(mission_config(mission_coupled()));
            testCase.verifyEqual(light.mass_properties.mass_kg, nominal.mass_kg);
            % At rest at its true weight: deeper in the ground contact than the nominal vehicle.
            normal = mission_config(mission_coupled()).initial_state;
            testCase.verifyGreaterThan(ic.x0(3), normal(3));
        end

        function aMissionWithoutTheNewFieldsGivesTheOldConfiguration(testCase)
            mission = mission_step_responses();
            start = plant.groundRestState(rigid_body_params().rigid_body_params, ground_contact_params().ground_contact_params);
            testCase.verifyEqual(mission_config(mission), struct("duration_s", 95, "profile", "x500_corrected", ...
                "initial_state", start, "thrust_sp", zeros(3, 1), "attitude_control", true, "position_control", true, ...
                "seed", 1, "mission", mission));
        end

        function everyPushStartsAHold(testCase)
            mission = mission_pushes();
            starts = [mission.segments.start_s];
            for push = mission.external_wrench_events
                i = find(starts == push.start_s);
                testCase.assertNumElements(i, 1);
                same = ["position_m", "velocity_m_s", "yaw_rad"];
                for field = same
                    testCase.verifyEqual(mission.segments(i).(field), mission.segments(i - 1).(field));
                end
            end
            kinds = [mission.external_wrench_events.force_frd_n; mission.external_wrench_events.torque_frd_nm];
            testCase.verifyTrue(all(any(kinds ~= 0, 2)), "every force and torque axis");
        end

        function badTimelinesAreRejected(testCase)
            testCase.verifyError(@() flight_timeline({1.01, "yaw_rad", 0}), "flight_timeline:input");
            testCase.verifyError(@() flight_timeline({0, "yaw_rad", 0}), "flight_timeline:input");
            testCase.verifyError(@() flight_timeline({1, "yaw", 0}), "flight_timeline:input");
            testCase.verifyError(@() flight_timeline({1, "yaw_rad"}), "flight_timeline:input");
            testCase.verifyError(@() flight_timeline({NaN, "yaw_rad", 0}), "flight_timeline:input");
        end

        function aPushMovesTheVehicle(testCase)
            % Up to 2 s after the first push; without it the vehicle hovers.
            mission = mission_pushes();
            push = mission.external_wrench_events(1);
            mission.external_wrench_events = push;
            mission.duration_s = push.start_s + 2;
            mission.segments = mission.segments(1:2);
            log = run_loop(mission_config(mission));
            [~, holds] = eval.missionMetrics(mission, log);
            testCase.log(1, sprintf("push of 6 N for 0.5 s: %.3f m", holds.position_max_m));
            testCase.verifyGreaterThan(holds.position_max_m, 0.1);
        end

        function theWindActsAtTheLevelsOfTheMission(testCase)
            % 4 s after take-off the wind to the east has moved the vehicle; at the default levels it does not feel it.
            mission = mission_wind();
            mission.duration_s = 6;
            mission.segments = mission.segments(1);
            log = run_loop(mission_config(mission));
            east = log.state(end, 2) - log.state(1, 2);
            testCase.log(1, sprintf("%.3f m to the east", east));
            testCase.verifyGreaterThan(east, 0.05);
            still = run_loop(mission_config(rmfield(mission, "levels")));
            testCase.verifyLessThan(abs(still.state(end, 2) - still.state(1, 2)), 0.01);
        end
    end
end
