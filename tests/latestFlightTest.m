classdef latestFlightTest < matlab.unittest.TestCase
    % tools/latest_flight.m (issue #358): the flight that ended last, from the Run button or from a shortcut, with the
    % parameters it was flown with. Needs the project paths and the model; nothing is saved.

    properties (Constant)
        Model = "uav_first_flight"
    end

    methods (TestClassSetup)
        function setUp(testCase)
            root = string(fileparts(fileparts(mfilename("fullpath"))));
            for folder = ["src", "tools", "tests", "config", "config/vehicle", "config/alloc", "config/ctrl", ...
                    "config/estimator", "config/profiles", "config/env", "config/power", "models/images"]
                testCase.applyFixture(matlab.unittest.fixtures.PathFixture(fullfile(root, folder)));
            end
        end
    end

    methods (TestMethodSetup)
        function keepTheWorkspace(testCase)
            for name = ["out", "last_flight"]
                if evalin("base", "exist('" + name + "', 'var')")
                    testCase.addTeardown(@assignin, "base", name, evalin("base", name));
                else
                    testCase.addTeardown(@evalin, "base", "clear " + name);
                end
                evalin("base", "clear " + name);
            end
            if bdIsLoaded(testCase.Model), close_system(testCase.Model, 0); end
            testCase.addTeardown(@() latestFlightTest.unload());
            root = fileparts(fileparts(mfilename("fullpath")));
            load_system(fullfile(root, "models", testCase.Model + ".slx"));
        end
    end

    methods (Static)
        function unload()
            if bdIsLoaded(latestFlightTest.Model), close_system(latestFlightTest.Model, 0); end
        end

        function out = fly(m, stop)
            out = sim(m, "StopTime", string(stop), "ReturnWorkspaceOutputs", "on");
        end

        function made = shortcutFlight(time)
            % What fly_case leaves, built by hand so that no second flight is needed.
            made = struct("name", "roll_step", "log", struct("marker", 1), "p_rotor", [], "p", struct("n", 1), ...
                "k", struct("gains", struct("MPC_THR_HOVER", 0.42)), "time", time);
        end
    end

    methods (Test)
        function withoutAFlightTheResultIsEmpty(testCase)
            testCase.verifyEmpty(latest_flight());
            assignin("base", "last_flight", "kept");
            assignin("base", "out", 3);
            testCase.verifyEmpty(latest_flight(), "variables of the same name that are no flights");
        end

        function aShortcutFlightIsReturnedWithWhatItFlewWith(testCase)
            assignin("base", "last_flight", latestFlightTest.shortcutFlight(datetime("now")));
            flight = latest_flight();
            testCase.verifyEqual(flight.source, "shortcut");
            testCase.verifyEqual(flight.name, "roll_step");
            testCase.verifyEqual(flight.hover_thrust, 0.42);
            testCase.verifyEqual(flight.k.gains.MPC_THR_HOVER, 0.42);
        end

        function aLastFlightWithoutParametersHasNoHoverThrust(testCase)
            old = struct("name", "x", "log", struct(), "p_rotor", []);
            assignin("base", "last_flight", old);
            flight = latest_flight();
            testCase.verifyTrue(isnan(flight.hover_thrust));
            testCase.verifyEmpty(flight.p);
        end

        function theLaterOfTheRunAndTheShortcutWins(testCase)
            m = testCase.Model;
            out = latestFlightTest.fly(m, 0.2);
            assignin("base", "out", out);
            assignin("base", "last_flight", latestFlightTest.shortcutFlight(datetime("now") - hours(1)));
            testCase.verifyEqual(latest_flight().source, "run", "the run is newer");
            assignin("base", "last_flight", latestFlightTest.shortcutFlight(datetime("now") + hours(1)));
            testCase.verifyEqual(latest_flight().source, "shortcut", "the shortcut flight is newer");
        end

        function aRunKeepsTheGainsItFlewWith(testCase)
            % Fly, change the gain, ask for the latest flight: the set value is the flown one, not the present one.
            m = testCase.Model;
            workspace = get_param(m, "ModelWorkspace");
            k = getVariable(workspace, "k"); flown = k.Value.gains.MPC_THR_HOVER;
            assignin("base", "out", latestFlightTest.fly(m, 0.2));
            changed = k; changed.Value.gains.MPC_THR_HOVER = flown + 0.1;
            assignin(workspace, "k", changed);
            testCase.addTeardown(@() assignin(workspace, "k", k));
            flight = latest_flight();
            testCase.verifyEqual(flight.source, "run");
            testCase.verifyEqual(flight.hover_thrust, flown);
            testCase.verifyEqual(flight.k.gains.MPC_THR_HOVER, flown);
            testCase.verifyEqual(flight.p.n_steps, numel(flight.log.time_s) - 1);
        end

        function aRunWithoutANoteHasNoHoverThrust(testCase)
            m = testCase.Model;
            out = latestFlightTest.fly(m, 0.2);
            assignin("base", "out", out);
            clear flown_parameters   % the notes are gone
            flight = testCase.verifyWarning(@latest_flight, "flown_parameters:unknown");
            testCase.verifyTrue(isnan(flight.hover_thrust));
        end

        function theAnalysisDrawsTheFlownSetValue(testCase)
            m = testCase.Model;
            figures = @() findall(groot, "Type", "figure", "Name", "Flight analysis"); delete(figures());
            testCase.addTeardown(@() delete(figures()));
            workspace = get_param(m, "ModelWorkspace");
            k = getVariable(workspace, "k"); flown = k.Value.gains.MPC_THR_HOVER;
            assignin("base", "out", latestFlightTest.fly(m, 6));
            changed = k; changed.Value.gains.MPC_THR_HOVER = flown + 0.1;
            assignin(workspace, "k", changed);
            testCase.addTeardown(@() assignin(workspace, "k", k));
            canvas_action("analyze", m);
            line = findall(figures(), "Type", "ConstantLine", "Label", "MPC_THR_HOVER");
            testCase.assertNotEmpty(line);
            testCase.verifyEqual(line(1).Value, flown, "AbsTol", 1e-12);
        end
    end
end
