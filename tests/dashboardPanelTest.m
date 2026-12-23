classdef dashboardPanelTest < matlab.unittest.TestCase
    % Dashboard panel of models/uav_first_flight.slx (issue #98, ADR-0006 D79): sliders on scalars of k, lamps on logged flags.
    % A run with a moved slider equals a run whose k has the same value, bit for bit: same code, same input.
    % Needs the project open (bus types and selectors from model_data.sldd).

    properties (Constant)
        Model = "uav_first_flight"
    end

    properties
        File
        Panel
    end

    methods (TestClassSetup)
        function setUp(testCase)
            root = string(fileparts(fileparts(mfilename("fullpath"))));
            testCase.File = fullfile(root, "models", testCase.Model + ".slx");
            for folder = ["src", "tools", "tests", "config", "config/vehicle", "config/alloc", "config/ctrl", ...
                    "config/estimator", "config/profiles", "config/env", "config/power"]
                testCase.applyFixture(matlab.unittest.fixtures.PathFixture(fullfile(root, folder)));
            end
            cache = testCase.applyFixture(matlab.unittest.fixtures.TemporaryFolderFixture);
            previous = Simulink.fileGenControl("getConfig");
            Simulink.fileGenControl("set", "CacheFolder", cache.Folder, "CodeGenFolder", cache.Folder);
            testCase.addTeardown(@() Simulink.fileGenControl("set", "CacheFolder", previous.CacheFolder, ...
                "CodeGenFolder", previous.CodeGenFolder));
            testCase.Panel = dashboard_panel();
        end
    end

    methods (TestMethodSetup)
        function freshModel(testCase)
            modelEquivalenceTest.close();
            load_system(testCase.File);
            testCase.addTeardown(@() modelEquivalenceTest.close());
        end
    end

    methods
        function k = k(testCase)
            k = getVariable(get_param(testCase.Model, "ModelWorkspace"), "k").Value;
        end

        function useSetup(testCase, cfg)
            % cfg in the model workspace, as a user who tunes the open model has it.
            [p, ic, ~, k] = models.firstFlightSetup(cfg);
            workspace = get_param(testCase.Model, "ModelWorkspace");
            assignin(workspace, "p", p);
            assignin(workspace, "ic", models.tunable(ic));
            assignin(workspace, "k", models.tunable(k));
        end

        function move(testCase, slider, value)
            set_param(testCase.Model + "/" + slider, "Value", char(string(value)));   % as the mouse does
        end
    end

    methods (Static)
        function y = state(out)
            y = out.logsout.get("x_k").Values.Data;
        end
    end

    methods (Test)
        function slidersMoveTheirOwnValueOnly(testCase)
            set_param(testCase.Model, "SimulationCommand", "update");   % without it only the first move of a slider acts
            base = modelTunableTest.leaves(testCase.k(), "k");
            for row = testCase.Panel.sliders'
                at = "k." + extractBefore(row(2) + "(", "(");
                index = double(string(regexp(row(2), "\d+(?=[,)])", "match")));   % (1,2) of an array, none for a scalar
                if isempty(index), index = 1; end
                index = num2cell(index);
                default = base{at}(index{:});
                testCase.verifyGreaterThanOrEqual(default, double(row(3)), row(1) + " lower limit");
                testCase.verifyLessThanOrEqual(default, double(row(4)), row(1) + " upper limit");
                value = double(string((double(row(3)) + 3 * double(row(4))) / 4));   % the number that the text gives
                testCase.move(row(1), value);
                expected = base;
                array = expected{at};
                array(index{:}) = value;
                expected{at} = array;
                testCase.verifyEqual(modelTunableTest.leaves(testCase.k(), "k"), expected, row(1));
                testCase.move(row(1), default);
                testCase.verifyEqual(modelTunableTest.leaves(testCase.k(), "k"), base, row(1) + " back");
            end
        end

        function lampsShowLoggedFlags(testCase)
            for row = testCase.Panel.lamps'
                binding = get_param(testCase.Model + "/" + row(1), "Binding");
                testCase.verifyEqual(string(binding.BlockPath.getBlock(1)), testCase.Model + "/" + row(2));
                testCase.verifyEqual(double(binding.OutputPortIndex), double(row(3)));
                port = get_param(testCase.Model + "/" + row(2), "PortHandles").Outport(double(row(3)));
                testCase.verifyEqual(string(get_param(port, "DataLoggingName")), row(1), "the lamp has the name of its signal");
                testCase.verifyTrue(contains(row(2), ["/g1/", "/g3/"]), "no lamp on a 4 kHz signal");
            end
        end

        function movedSliderEqualsARunWithThatK(testCase)
            cfg = modelTunableTest.air();
            changed = cfg;
            changed.gains.MC_ROLL_P = 9;
            expected = testCase.state(sim(flight_input(changed, testCase.File)));
            testCase.useSetup(cfg);
            base = testCase.state(sim(testCase.Model));
            testCase.move("MC_ROLL_P", 9);
            testCase.verifyEqual(testCase.state(sim(testCase.Model)), expected, "bit for bit");
            testCase.verifyNotEqual(base, expected);
            % The run tools take k from the cfg, whatever the sliders say, and warn about nothing.
            out = testCase.verifyWarningFree(@() sim(flight_input(cfg, testCase.File)));
            testCase.verifyEqual(testCase.state(out), base);
            testCase.verifyEqual(testCase.k().gains.MC_ROLL_P, 9, "the open model keeps the moved value");
        end

        function sliderActsDuringARun(testCase)
            cfg = modelTunableTest.air();
            testCase.useSetup(cfg);
            base = testCase.state(sim(testCase.Model));
            run = simulation(testCase.Model);
            step(run, PauseTime = 0.3);
            testCase.move("MC_ROLL_P", 9);
            testCase.verifyEqual(testCase.k().gains.MC_ROLL_P, 9);
            resume(run);
            limit = tic;
            while run.Status ~= "inactive" && run.Status ~= "stopped" && toc(limit) < 120, pause(0.1); end
            moved = testCase.state(run.SimulationOutput);
            testCase.assertSize(moved, size(base));
            first = find(any(moved ~= base, 2), 1);
            testCase.verifyGreaterThan((first - 1) * 0.25e-3, 0.3 - 1e-9, "nothing changes before the move");
            testCase.verifyLessThan((first - 1) * 0.25e-3, 0.35, "the response changes soon after it");
        end
    end
end
