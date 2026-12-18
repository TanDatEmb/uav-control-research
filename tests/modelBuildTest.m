classdef modelBuildTest < matlab.unittest.TestCase
    % Codegen spike (issue #47): can a MATLAB Function block call a +pkg function with struct state, struct
    % parameters from a data dictionary and repo-style error ids, in a fixed-step discrete model at 0.25 ms and
    % 2 ms? The models are built in a temporary folder by the helper below, so no .slx is committed.
    %
    % Tolerance of rk4InBlockMatchesMatlab: the block runs the same code on the same inputs, so 1e-12 abs
    % (the issue's figure) is far above rounding; any real difference is a state or parameter handling bug.

    properties (Constant)
        PlantDt = 0.00025;
        ControlDt = 0.002;
        Steps = 100;
        Mass = 2.0643076923076924;
    end

    properties
        Folder
        Name = "spike_codegen";
    end

    methods (TestClassSetup)
        function addFolders(testCase)
            root = fileparts(fileparts(mfilename("fullpath")));
            testCase.applyFixture(matlab.unittest.fixtures.PathFixture(fullfile(root, "src")));
            testCase.applyFixture(matlab.unittest.fixtures.PathFixture(fullfile(root, "tests")));
            testCase.applyFixture(matlab.unittest.fixtures.PathFixture(fullfile(root, "config", "vehicle")));
        end
    end

    methods (TestMethodSetup)
        function makeFolder(testCase)
            fixture = testCase.applyFixture(matlab.unittest.fixtures.TemporaryFolderFixture);
            testCase.Folder = string(fixture.Folder);
            testCase.applyFixture(matlab.unittest.fixtures.CurrentFolderFixture(testCase.Folder));
            testCase.addTeardown(@() modelBuildTest.closeAll());
        end
    end

    methods (Static)
        function closeAll()
            bdclose("all");
            Simulink.data.dictionary.closeAll("-discard");
        end

        function [F, T] = inputs()
            F = [0.3; -0.2; -2.0643076923076924 * 9.80665 * 1.1];   % N, FRD
            T = [1e-3; -2e-3; 5e-4];                                  % N m, FRD
        end

        function x0 = initialState()
            x0 = [0; 0; -10; 0; 0; 0; 1; 0; 0; 0; 0; 0; 0];
        end

        function found = hasId(ME, id)
            found = strcmp(ME.identifier, id) || contains(ME.message, id);
            for k = 1:numel(ME.cause)
                found = found || modelBuildTest.hasId(ME.cause{k}, id);
            end
        end

        function model = buildModel(folder, F, T)
            % plant block (0.25 ms) -> Rate Transition -> control block (2 ms), parameters from a dictionary.
            name = "spike_codegen";
            dict = Simulink.data.dictionary.create(fullfile(folder, "spike.sldd"));
            section = getSection(dict, "Design Data");
            addEntry(section, "p_vehicle", modelBuildTest.parameter(rigid_body_params().rigid_body_params));
            addEntry(section, "p_ctrl", modelBuildTest.parameter(struct("gain", 2.0, "limit", 5.0)));
            saveChanges(dict);
            new_system(name);
            model = name;
            set_param(name, "DataDictionary", "spike.sldd", "Solver", "FixedStepDiscrete", "SolverType", "Fixed-step", ...
                "FixedStep", num2str(modelBuildTest.PlantDt), "StopTime", num2str(modelBuildTest.Steps * modelBuildTest.PlantDt), ...
                "EnableMultiTasking", "off");
            add_block("simulink/Sources/Constant", name + "/F", "Value", mat2str(F));
            add_block("simulink/Sources/Constant", name + "/T", "Value", mat2str(T));
            modelBuildTest.addFunctionBlock(name + "/plant_block", modelBuildTest.plantScript(), "p_vehicle", modelBuildTest.PlantDt);
            add_block("simulink/Signal Attributes/Rate Transition", name + "/RT", "OutPortSampleTime", num2str(modelBuildTest.ControlDt));
            modelBuildTest.addFunctionBlock(name + "/ctrl_block", modelBuildTest.controlScript(), "p_ctrl", modelBuildTest.ControlDt);
            add_block("simulink/Sinks/To Workspace", name + "/xlog", "VariableName", "xlog", "SaveFormat", "Array", "SampleTime", "-1");
            add_block("simulink/Sinks/To Workspace", name + "/ylog", "VariableName", "ylog", "SaveFormat", "Array", "SampleTime", "-1");
            add_line(name, "F/1", "plant_block/1");
            add_line(name, "T/1", "plant_block/2");
            add_line(name, "plant_block/1", "xlog/1");
            add_line(name, "plant_block/1", "RT/1");
            add_line(name, "RT/1", "ctrl_block/1");
            add_line(name, "ctrl_block/1", "ylog/1");
        end

        function p = parameter(value)
            p = Simulink.Parameter(value);
            p.CoderInfo.StorageClass = "Auto";   % non-tunable: inlined into the code
        end

        function addFunctionBlock(path, script, parameterName, dt)
            add_block("simulink/User-Defined Functions/MATLAB Function", path);
            root = sfroot;
            chart = root.find("-isa", "Stateflow.EMChart", "Path", char(path));
            chart.Script = char(script);
            chart.ChartUpdate = "DISCRETE";
            chart.SampleTime = num2str(dt);
            d = Stateflow.Data(chart);
            d.Name = char(parameterName);
            d.Scope = "Parameter";
        end

        function s = plantScript()
            s = join([ ...
                "function x_out = plant_block(F, T)"
                "%#codegen"
                "dt = 0.00025;"
                "persistent x"
                "if isempty(x)"
                "    x = [0; 0; -10; 0; 0; 0; 1; 0; 0; 0; 0; 0; 0];"
                "end"
                "x_out = x;"
                "x = plant.rk4Step(x, F, T, dt, p_vehicle);"
                "end"], newline);
        end

        function s = controlScript()
            s = join([ ...
                "function y = ctrl_block(u)"
                "%#codegen"
                "dt = 0.002;"
                "persistent s"
                "if isempty(s)"
                "    s = spikeCodegen.stepInit();"
                "end"
                "[y, s] = spikeCodegen.step(u(3), s, p_ctrl, dt);"
                "end"], newline);
        end
    end

    methods (Test)
        function modelCompilesInNormalMode(testCase)
            [F, T] = modelBuildTest.inputs();
            model = modelBuildTest.buildModel(testCase.Folder, F, T);
            set_param(model, "SimulationCommand", "update");
            testCase.verifyEqual(string(get_param(model, "SimulationStatus")), "stopped");
        end

        function blockSampleTimeMatchesDt(testCase)
            [F, T] = modelBuildTest.inputs();
            model = modelBuildTest.buildModel(testCase.Folder, F, T);
            set_param(model, "SimulationCommand", "update");
            root = sfroot;
            blocks = [model + "/plant_block", model + "/ctrl_block"];
            literal = zeros(1, 2);
            for k = 1:2
                chart = root.find("-isa", "Stateflow.EMChart", "Path", char(blocks(k)));
                token = regexp(chart.Script, "dt = ([0-9.e-]+);", "tokens", "once");
                literal(k) = str2double(token{1});
                compiled = get_param(blocks(k), "CompiledSampleTime");
                testCase.verifyEqual(compiled(1), literal(k), "AbsTol", 0, "block " + k);
            end
            testCase.verifyEqual(literal, [modelBuildTest.PlantDt, modelBuildTest.ControlDt]);
        end

        function rk4InBlockMatchesMatlab(testCase)
            [F, T] = modelBuildTest.inputs();
            model = modelBuildTest.buildModel(testCase.Folder, F, T);
            out = sim(model);
            xBlock = squeeze(out.xlog);
            if size(xBlock, 1) ~= 13, xBlock = xBlock'; end
            params = rigid_body_params().rigid_body_params;
            x = modelBuildTest.initialState();
            expected = zeros(13, modelBuildTest.Steps + 1);
            for k = 0:modelBuildTest.Steps
                expected(:, k + 1) = x;
                x = plant.rk4Step(x, F, T, modelBuildTest.PlantDt, params);
            end
            testCase.verifySize(xBlock, size(expected));
            testCase.verifyLessThanOrEqual(max(abs(xBlock - expected), [], "all"), 1e-12);
            testCase.verifyGreaterThan(norm(expected(:, end) - expected(:, 1)), 1e-3, "the state really moved");
        end

        function controlBlockMatchesMatlabAtTheSlowRate(testCase)
            [F, T] = modelBuildTest.inputs();
            model = modelBuildTest.buildModel(testCase.Folder, F, T);
            out = sim(model);
            xBlock = squeeze(out.xlog);
            if size(xBlock, 1) ~= 13, xBlock = xBlock'; end
            y = squeeze(out.ylog);
            s = spikeCodegen.stepInit();
            p = struct("gain", 2.0, "limit", 5.0);
            expected = zeros(1, numel(y));
            % Rate Transition fast to slow: the control block sees the plant sample taken at its own hit
            % (every 8th plant sample, no delay), as in the spec (section A rate groups).
            for k = 1:numel(y)
                held = xBlock(3, 8 * (k - 1) + 1);
                [expected(k), s] = spikeCodegen.step(held, s, p, modelBuildTest.ControlDt);
            end
            testCase.verifyEqual(y(:)', expected, "AbsTol", 1e-12);
        end

        function uint64BusElementPassesThroughBlock(testCase)
            % ICD rev 2 Q5: a uint64 microsecond timestamp inside a bus must go through a MATLAB Function block
            % and its seconds conversion must be exact on the 250 us grid. 2^53 us is exactly representable
            % as double, so the conversion double(t) * 1e-6 is checked against t / 1e6 within one ulp.
            elements = {"timestamp", "uint64"; "value", "double"};
            for k = 1:size(elements, 1)
                e(k) = Simulink.BusElement; %#ok<AGROW>
                e(k).Name = elements{k, 1};
                e(k).DataType = elements{k, 2};
            end
            bus = Simulink.Bus;
            bus.Elements = e;
            assignin("base", "SpikeStamped", bus);
            testCase.addTeardown(@() evalin("base", "clear SpikeStamped"));
            name = "spike_uint64";
            new_system(name);
            set_param(name, "Solver", "FixedStepDiscrete", "SolverType", "Fixed-step", "FixedStep", "0.00025", "StopTime", "0");
            add_block("simulink/Sources/Constant", name + "/t", "Value", "uint64(123456750)", "OutDataTypeStr", "uint64");
            add_block("simulink/Sources/Constant", name + "/v", "Value", "0.5");
            add_block("simulink/Signal Routing/Bus Creator", name + "/bc", "Inputs", "2", "OutDataTypeStr", "Bus: SpikeStamped");
            add_block("simulink/User-Defined Functions/MATLAB Function", name + "/seconds");
            chart = sfroot().find("-isa", "Stateflow.EMChart", "Path", char(name + "/seconds"));
            chart.Script = char(join(["function y = seconds(u)", "%#codegen", "y = double(u.timestamp) * 1e-6 + u.value;", "end"], newline));
            u = chart.find("-isa", "Stateflow.Data", "Name", "u");
            u.DataType = "Bus: SpikeStamped";
            add_block("simulink/Sinks/To Workspace", name + "/ylog", "VariableName", "ylog", "SaveFormat", "Array");
            set_param(add_line(name, "t/1", "bc/1"), "Name", "timestamp");
            set_param(add_line(name, "v/1", "bc/2"), "Name", "value");
            add_line(name, "bc/1", "seconds/1");
            add_line(name, "seconds/1", "ylog/1");
            out = sim(name);
            testCase.verifyEqual(out.ylog(1), 123.45675 + 0.5, "RelTol", 4 * eps);
        end

        function repoStyleErrorIdsSurviveTheBlock(testCase)
            F = [NaN; 0; 0];
            model = modelBuildTest.buildModel(testCase.Folder, F, [0; 0; 0]);
            try
                sim(model);
                caught = [];
            catch ME
                caught = ME;
            end
            testCase.verifyNotEmpty(caught, "simulation must fail on a NaN force");
            testCase.verifyTrue(modelBuildTest.hasId(caught, "plant:nonfinite"), "the repo error id must reach the user");
        end
    end
end
