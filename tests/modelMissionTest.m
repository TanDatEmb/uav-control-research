classdef modelMissionTest < matlab.unittest.TestCase
    % models/uav_first_flight.slx flies a mission (issue #319): the segment kinds of the example mission in a shorter flight,
    % against tools/run_loop.m with the limits of modelEquivalenceTest (1a, 1b, 1d). Needs the project open.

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
        function modelFliesTheMissionAsRunLoop(testCase)
            mission = modelMissionTest.short();
            cfg = mission_config(mission);
            [a, ev] = run_loop(cfg);
            b = run_flight(cfg);
            modelEquivalenceTest.verifySplit(testCase, "mission 20 s", a, ev, b, false, [3e-7, 3e-3]);
            % The setpoint of a segment that starts "here" is the position of the vehicle, so it carries the difference of 1a and
            % not an exact value as in the first flight: which setpoints are set is exact, the position is within the limit of 1a.
            ea = modelEquivalenceTest.loopEvents(a, ev);
            eb = modelEquivalenceTest.modelEvents(b, numel(a.time_s), a.time_s(2));
            testCase.verifyEqual(isnan(eb.sequence_setpoint), isnan(ea.sequence_setpoint), "same setpoints set at every step");
            testCase.verifyEqual(eb.sequence_setpoint(:, 1:3), ea.sequence_setpoint(:, 1:3), "AbsTol", 1e-6, "position setpoint, m");
            modelEquivalenceTest.verifyEvents(testCase, rmfield(ea, "sequence_setpoint"), rmfield(eb, "sequence_setpoint"), a.time_s);
            % The attitude segment flies its attitude, with position control open.
            q = b.signals.vehicle_attitude_setpoint;
            t = seconds(q.Time);
            open = t >= 7 - 1e-9 & t < 8 - 1e-9;
            testCase.verifyEqual(nnz(open), 50);
            kinds = ctrl.missionTable(mission.arm_time_s, mission.segments);
            i = find(kinds.attitude_on);
            testCase.assertNumElements(i, 1);
            testCase.verifyEqual(q.q_d(open, :), repmat(kinds.q_d(:, i)', 50, 1), "AbsTol", 1e-12);
            vel = b.signals.vel_sp;
            t = seconds(vel.Time);
            testCase.verifyEqual(vel.Data(t >= 7 - 1e-9 & t < 8 - 1e-9, :), zeros(50, 3), "position control open");
        end

        function theSettingsChooseAMission(testCase)
            model = modelEquivalenceTest.Model;
            load_system(fullfile(fileparts(fileparts(mfilename("fullpath"))), "models", model + ".slx"));
            testCase.addTeardown(@() modelEquivalenceTest.close());
            name = mission_names();
            testCase.assertNotEmpty(name);
            levels = settings_now(model);
            settings_choose(model, name(1), levels);
            [~, flight] = settings_now(model);
            testCase.verifyEqual(string(flight), name(1));
            k = getVariable(get_param(model, "ModelWorkspace"), "k").Value;
            testCase.verifyEqual(nnz(k.flight_sequence.start_s < 1e9), numel(feval(name(1)).segments));
            testCase.verifyEqual(string(get_param(model, "Dirty")), "off");
            % Fast Restart keeps the fields of the compiled model: another mission may follow, a flight sequence may not.
            cfg = mission_config(feval(name(1)));
            set_param(model, "FastRestart", "on");
            in = flight_input(cfg);
            testCase.verifyClass(in, "Simulink.SimulationInput");
            testCase.verifyClass(flight_input(mission_config(modelMissionTest.short())), "Simulink.SimulationInput");
            testCase.verifyError(@() flight_input(runLoopGoldenTest.firstFlight()), "run_flight:structure");
            set_param(model, "FastRestart", "off");
            settings_choose(model, "first_flight", levels);
            k = getVariable(get_param(model, "ModelWorkspace"), "k").Value;
            testCase.verifyTrue(isfield(k.flight_sequence, "offset_m"));
        end
    end

    methods (Static, Access = private)
        function mission = short()
            % Hold, attitude, hold here, velocity, acceleration, smoothed way home.
            mission = mission_step_responses();
            seg = mission.segments([1, 5, 4, 3, 8, 10]);
            start = num2cell([0, 7, 8, 10, 12, 14]);
            [seg.start_s] = start{:};
            mission.segments = seg;
            mission.duration_s = 20;
        end
    end
end
