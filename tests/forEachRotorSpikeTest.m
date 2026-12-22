classdef forEachRotorSpikeTest < matlab.unittest.TestCase
    % For Each rotor spike (issue #83, ADR-0005 D33): can one scalar rotor function run CA_ROTOR_COUNT times in a
    % For Each Subsystem, with the 1x4 struct array p_rotor partitioned per iteration, the whole p_propulsion (enum
    % level and logical switch) non-tunable, per-iteration persistent state, and code generation? The models are built
    % in a temporary folder, so no .slx is committed. Kept as the spike record: the Owner chose fallback A (ADR-0005 D33), so the For Each parts apply only if For Each is revisited.
    %
    % Tolerance of forEachMatchesMatlabLoop: the block runs the same function on the same inputs, so 1e-12 (the
    % issue's figure, absolute, thrust in N of order 1) is far above rounding; a real difference is a state or
    % parameter handling bug. Criterion 8 (runtime) is logged; only the For Each to single-block ratio is asserted (> 2).

    properties (Constant)
        Dt = 0.00025;           % s, plant step
        Steps = 4000;           % samples compared with the MATLAB loop
        RotorCount = 4;         % CA_ROTOR_COUNT of the x500
        OutputSlots = 16;       % actuator_outputs.output
    end

    properties
        Folder
    end

    methods (TestClassSetup)
        function addFolders(testCase)
            root = fileparts(fileparts(mfilename("fullpath")));
            testCase.applyFixture(matlab.unittest.fixtures.PathFixture(fullfile(root, "src")));
            testCase.applyFixture(matlab.unittest.fixtures.PathFixture(fullfile(root, "tests")));
        end
    end

    methods (TestMethodSetup)
        function makeFolder(testCase)
            fixture = testCase.applyFixture(matlab.unittest.fixtures.TemporaryFolderFixture);
            testCase.Folder = string(fixture.Folder);
            testCase.applyFixture(matlab.unittest.fixtures.CurrentFolderFixture(testCase.Folder));
            testCase.addTeardown(@() forEachRotorSpikeTest.closeAll());
        end
    end

    methods (Static)
        function closeAll()
            % Only what the tests create: other open models and dictionaries of the user stay untouched.
            for model = ["spike_foreach", "spike_foreach_b", "spike_foreach_c"]
                if bdIsLoaded(model), close_system(model, 0); end
                try Simulink.data.dictionary.closeAll(char(model + ".sldd"), "-discard"); catch, end %#ok<NOCOM>
            end
        end

        function pr = defaultRotors()
            pr = repmat(struct("thrust_scale", 1, "time_constant_scale", 1), 1, forEachRotorSpikeTest.RotorCount);
        end

        function pp = defaultPropulsion()
            pp = struct("level", spikeForEach.SpikeLevel.L1, "use_speed_limit", true);
        end

        function opts = options(varargin)
            opts = struct("name", "spike_foreach", "variant", "foreach", "pr", forEachRotorSpikeTest.defaultRotors(), ...
                "pp", forEachRotorSpikeTest.defaultPropulsion(), "prTunable", true, "maskTunable", "on", "logging", true, ...
                "steps", forEachRotorSpikeTest.Steps);
            for k = 1:2:numel(varargin)
                opts.(varargin{k}) = varargin{k + 1};
            end
        end

        function model = buildModel(folder, opts)
            % src (16x1) -> Selector (outside) -> For Each over the first 4 slots -> To Workspace, or the same in
            % one MATLAB Function block (fallback A).
            name = char(opts.name);
            dt = forEachRotorSpikeTest.Dt;
            dictFile = [name '.sldd'];
            dict = Simulink.data.dictionary.create(fullfile(folder, dictFile));
            section = getSection(dict, "Design Data");
            addEntry(section, "p_rotor", forEachRotorSpikeTest.parameter(opts.pr));
            addEntry(section, "p_propulsion", forEachRotorSpikeTest.parameter(opts.pp));
            saveChanges(dict);
            new_system(name);
            model = string(name);
            set_param(name, "DataDictionary", dictFile, "Solver", "FixedStepDiscrete", "SolverType", "Fixed-step", ...
                "FixedStep", num2str(dt), "StopTime", sprintf("%.17g", (opts.steps - 1) * dt), "EnableMultiTasking", "off", ...
                "DefaultParameterBehavior", "Inlined", "SignalLogging", "off");
            forEachRotorSpikeTest.addFunctionBlock(name + "/src", forEachRotorSpikeTest.sourceScript(), dt, {});
            add_block("simulink/Sinks/To Workspace", name + "/ylog", "VariableName", "ylog", "SaveFormat", "Array", "SampleTime", "-1");
            % Same source, Selector and sink in every variant, so only the rotor stage differs (runtime comparison).
            add_block("simulink/Signal Routing/Selector", name + "/Sel", "NumberOfDimensions", "1", ...
                "InputPortWidth", num2str(forEachRotorSpikeTest.OutputSlots), "IndexMode", "One-based", ...
                "IndexOptionArray", {'Index vector (dialog)'}, "IndexParamArray", {char("1:" + forEachRotorSpikeTest.RotorCount)});
            add_line(name, "src/1", "Sel/1");
            switch opts.variant
                case "foreach"
                    forEachRotorSpikeTest.addForEach(name + "/FE", opts);
                    add_line(name, "Sel/1", "FE/1");
                    add_line(name, "FE/1", "ylog/1");
                    if opts.logging
                        ports = get_param(name + "/FE", "PortHandles");
                        set_param(ports.Outport(1), "DataLogging", "on", "DataLoggingNameMode", "Custom", "DataLoggingName", "rotor_thrust");
                    end
                case "fallback"
                    forEachRotorSpikeTest.addFunctionBlock(name + "/rotors", forEachRotorSpikeTest.fallbackScript(), dt, ...
                        {"p_rotor", true; "p_propulsion", false});
                    add_line(name, "Sel/1", "rotors/1");
                    add_line(name, "rotors/1", "ylog/1");
                otherwise   % "base": no rotor stage, the cost of source, Selector and sink alone
                    add_line(name, "Sel/1", "ylog/1");
            end
        end

        function p = parameter(value)
            p = Simulink.Parameter(value);
            p.CoderInfo.StorageClass = "Auto";   % with DefaultParameterBehavior Inlined: a constant in the code
        end

        function addForEach(path, opts)
            % Mask parameter p_rotor (the whole 1x4 struct array), partitioned by the For Each block along dim 2.
            add_block("simulink/Ports & Subsystems/For Each Subsystem", path);
            mask = Simulink.Mask.create(char(path));
            mask.addParameter("Type", "edit", "Name", "p_rotor", "Prompt", "p_rotor", "Value", "p_rotor", "Tunable", opts.maskTunable);
            set_param(path + "/For Each", "SubsysMaskParameterPartition", {'on'}, ...
                "SubsysMaskParameterPartitionDimension", {'2'}, "SubsysMaskParameterPartitionWidth", {'1'});
            delete_line(path, "In1/1", "Out1/1");
            forEachRotorSpikeTest.addFunctionBlock(path + "/rotor", forEachRotorSpikeTest.rotorScript(), [], ...
                {"p_rotor", opts.prTunable; "p_propulsion", false});
            add_line(path, "In1/1", "rotor/1");
            add_line(path, "rotor/1", "Out1/1");
        end

        function addFunctionBlock(path, script, dt, parameters)
            % parameters: n-by-2 cell, {name, tunable}. An empty dt keeps the inherited sample time.
            add_block("simulink/User-Defined Functions/MATLAB Function", path);
            chart = sfroot().find("-isa", "Stateflow.EMChart", "Path", char(path));
            chart.Script = char(script);
            if ~isempty(dt)
                chart.ChartUpdate = "DISCRETE";
                chart.SampleTime = num2str(dt);
            end
            for k = 1:size(parameters, 1)
                d = Stateflow.Data(chart);
                d.Name = parameters{k, 1};
                d.Scope = "Parameter";
                d.Tunable = parameters{k, 2};
            end
        end

        function s = fill(s)
            s = replace(s, ["@DT@", "@N@"], [sprintf("%.17g", forEachRotorSpikeTest.Dt), string(forEachRotorSpikeTest.RotorCount)]);
        end

        function s = sourceScript()
            s = join([ ...
                "function u = src()"
                "%#codegen"
                "persistent k"
                "if isempty(k), k = 0; end"
                "u = spikeForEach.command(k, @DT@);"
                "k = k + 1;"
                "end"], newline);
            s = forEachRotorSpikeTest.fill(s);
        end

        function s = rotorScript()
            s = join([ ...
                "function y = rotor(u)"
                "%#codegen"
                "persistent s"
                "if isempty(s), s = spikeForEach.spikeRotorInit(); end"
                "[y, s] = spikeForEach.spikeRotor(u, s, p_rotor, p_propulsion, @DT@);"
                "end"], newline);
            s = forEachRotorSpikeTest.fill(s);
        end

        function s = fallbackScript()
            s = join([ ...
                "function y = rotors(u)"
                "%#codegen"
                "persistent s"
                "if isempty(s), s = repmat(spikeForEach.spikeRotorInit(), 1, @N@); end"
                "y = zeros(@N@, 1);"
                "for i = 1:@N@"
                "    [y(i), s(i)] = spikeForEach.spikeRotor(u(i), s(i), p_rotor(i), p_propulsion, @DT@);"
                "end"
                "end"], newline);
            s = forEachRotorSpikeTest.fill(s);
        end

        function y = simulate(model)
            out = sim(model);
            y = squeeze(out.ylog);
            if size(y, 2) ~= forEachRotorSpikeTest.RotorCount, y = y'; end
        end

        function y = matlabLoop(pr, pp, steps)
            % The same scalar function in a plain MATLAB loop: one state per rotor.
            y = zeros(steps, forEachRotorSpikeTest.RotorCount);
            s = repmat(spikeForEach.spikeRotorInit(), 1, forEachRotorSpikeTest.RotorCount);
            for k = 0:steps - 1
                u = spikeForEach.command(k, forEachRotorSpikeTest.Dt);
                for i = 1:forEachRotorSpikeTest.RotorCount
                    [y(k + 1, i), s(i)] = spikeForEach.spikeRotor(u(i), s(i), pr(i), pp, forEachRotorSpikeTest.Dt);
                end
            end
        end
    end

    methods (Test)
        function forEachBuildsAndRunsFixedStep(testCase)
            % Criterion 1: 4 iterations over the first 4 of 16 slots, Selector outside the For Each, fixed step 0.25 ms.
            opts = forEachRotorSpikeTest.options();
            model = forEachRotorSpikeTest.buildModel(testCase.Folder, opts);
            set_param(model, "SimulationCommand", "update");
            testCase.verifyEqual(string(get_param(model, "SimulationStatus")), "stopped");
            testCase.verifyEqual(string(get_param(model, "SolverType")), "Fixed-step");
            testCase.verifyEqual(str2double(get_param(model, "FixedStep")), forEachRotorSpikeTest.Dt, "AbsTol", 0);
            testCase.verifyEqual(string(get_param(model + "/Sel", "Parent")), model, "Selector sits outside the For Each");
            testCase.verifyEqual(string(get_param(model + "/FE/For Each", "BlockType")), "ForEach");
            feval(model, [], [], [], "compile");
            guard = onCleanup(@() feval(model, [], [], [], "term"));
            selectorPorts = get_param(model + "/Sel", "CompiledPortWidths");
            rotorPorts = get_param(model + "/FE/rotor", "CompiledPortWidths");
            testCase.verifyEqual([selectorPorts.Inport selectorPorts.Outport], [forEachRotorSpikeTest.OutputSlots forEachRotorSpikeTest.RotorCount]);
            testCase.verifyEqual([rotorPorts.Inport rotorPorts.Outport], [1 1], "one scalar per iteration");
            compiled = get_param(model + "/FE/rotor", "CompiledSampleTime");
            clear guard   % ends the compile before the next simulation
            testCase.verifyEqual(compiled(:)', [forEachRotorSpikeTest.Dt, 0], "AbsTol", 0);
            y = forEachRotorSpikeTest.simulate(model);
            testCase.verifySize(y, [forEachRotorSpikeTest.Steps, forEachRotorSpikeTest.RotorCount]);
        end

        function pRotorIsPartitionedPerIteration(testCase)
            % Criterion 2: changing p_rotor(3).thrust_scale changes only output 3, by exactly that factor.
            base = forEachRotorSpikeTest.options();
            yBase = forEachRotorSpikeTest.simulate(forEachRotorSpikeTest.buildModel(testCase.Folder, base));
            pr = forEachRotorSpikeTest.defaultRotors();
            pr(3).thrust_scale = 1.5;
            changed = forEachRotorSpikeTest.options("name", "spike_foreach_b", "pr", pr);
            yChanged = forEachRotorSpikeTest.simulate(forEachRotorSpikeTest.buildModel(testCase.Folder, changed));
            for i = [1 2 4]
                testCase.verifyEqual(yChanged(:, i), yBase(:, i), "AbsTol", 0, "output " + i + " unchanged");
            end
            testCase.verifyEqual(yChanged(:, 3), 1.5 * yBase(:, 3), "AbsTol", 1e-12);
            testCase.verifyGreaterThan(max(abs(yBase(:, 3))), 1, "output 3 really moves");
        end

        function eachIterationReadsItsOwnElement(testCase)
            % Criterion 2, stronger: all four elements differ; each output equals the loop with its own element.
            pr = forEachRotorSpikeTest.defaultRotors();
            for i = 1:4
                pr(i).thrust_scale = 1 + 0.1 * i;
                pr(i).time_constant_scale = 1 + 0.25 * i;
            end
            opts = forEachRotorSpikeTest.options("pr", pr);
            y = forEachRotorSpikeTest.simulate(forEachRotorSpikeTest.buildModel(testCase.Folder, opts));
            expected = forEachRotorSpikeTest.matlabLoop(pr, opts.pp, forEachRotorSpikeTest.Steps);
            testCase.verifyLessThanOrEqual(max(abs(y - expected), [], "all"), 1e-12);
        end

        function wholePropulsionStructReachesEveryIteration(testCase)
            % Criteria 2b, 4 and 9: the block receives the whole p_propulsion (enum level, logical switch) next to
            % p_rotor(i); both effects reach all four iterations. L0 vs L1 is the factor 1/0.9 in kF.
            opts = forEachRotorSpikeTest.options();
            testCase.verifyClass(opts.pp.level, "spikeForEach.SpikeLevel");
            testCase.verifyClass(opts.pp.use_speed_limit, "logical");
            yL1 = forEachRotorSpikeTest.simulate(forEachRotorSpikeTest.buildModel(testCase.Folder, opts));
            pp = opts.pp;
            pp.level = spikeForEach.SpikeLevel.L0;
            L0 = forEachRotorSpikeTest.options("name", "spike_foreach_b", "pp", pp);
            yL0 = forEachRotorSpikeTest.simulate(forEachRotorSpikeTest.buildModel(testCase.Folder, L0));
            testCase.verifyEqual(yL1, 0.9 * yL0, "AbsTol", 1e-12, "level reaches every rotor");
            % The logical switch, in the model: speeds pass 900 rad/s, so the limit bites on every rotor.
            off = opts.pp;
            off.use_speed_limit = false;
            offOpts = forEachRotorSpikeTest.options("name", "spike_foreach_c", "pp", off);
            yFree = forEachRotorSpikeTest.simulate(forEachRotorSpikeTest.buildModel(testCase.Folder, offOpts));
            testCase.verifyEqual(yFree, forEachRotorSpikeTest.matlabLoop(opts.pr, off, forEachRotorSpikeTest.Steps), "AbsTol", 1e-12, "switch off");
            testCase.verifyEqual(yL1, forEachRotorSpikeTest.matlabLoop(opts.pr, opts.pp, forEachRotorSpikeTest.Steps), "AbsTol", 1e-12, "switch on");
            testCase.verifyGreaterThan(max(abs(yFree - yL1), [], 1), 1e-3 * ones(1, forEachRotorSpikeTest.RotorCount), "the switch changes every rotor");
        end

        function parametersAreNonTunableConstantsExceptPRotor(testCase)
            % Criteria 2 and 4: p_propulsion non-tunable; p_rotor tunable (For Each only: the partitioned mask parameter).
            model = forEachRotorSpikeTest.buildModel(testCase.Folder, forEachRotorSpikeTest.options());
            testCase.verifyEqual(string(get_param(model, "DefaultParameterBehavior")), "Inlined");
            chart = sfroot().find("-isa", "Stateflow.EMChart", "Path", char(model + "/FE/rotor"));
            data = chart.find("-isa", "Stateflow.Data", "Scope", "Parameter");
            names = string({data.Name});
            tunable = containers.Map(cellstr(names), {data.Tunable});
            testCase.verifyFalse(tunable("p_propulsion"));
            testCase.verifyTrue(tunable("p_rotor"));
        end

        function partitionedPRotorMustBeTunable(testCase)
            % Criterion 2 (parameter list of #56): a non-tunable p_rotor in the block cannot reference the partitioned
            % mask parameter. With For Each the rule is therefore p_rotor tunable, p_propulsion non-tunable (the Owner chose fallback A, so #56 does not need tunable p_rotor; p_propulsion stays non-tunable).
            opts = forEachRotorSpikeTest.options("prTunable", false);
            model = forEachRotorSpikeTest.buildModel(testCase.Folder, opts);
            try
                sim(model);
                message = "";
            catch err
                message = string(err.message);
            end
            testCase.verifySubstring(message, "cannot reference partitioned mask parameter");
        end

        function partitionedMaskParameterMustBeTunable(testCase)
            % Same rule for the mask parameter itself: "off" there is rejected too (block data tunable), with a less
            % direct Stateflow error (output sizes and types cannot be determined) instead of the message above.
            opts = forEachRotorSpikeTest.options("maskTunable", "off");
            model = forEachRotorSpikeTest.buildModel(testCase.Folder, opts);
            try
                sim(model);
                ids = strings(0, 1);
            catch err
                ids = [string(err.identifier); cellfun(@(c) string(c.identifier), err.cause(:))];
            end
            testCase.verifyTrue(any(ids == "Stateflow:translate:SFcnErrorStatus"), "simulation is rejected");
        end

        function persistentStateIsPerIteration(testCase)
            % Criterion 3: identical parameters, different commands per slot: the four states must differ and each
            % must follow its own command history (a shared persistent would couple them).
            opts = forEachRotorSpikeTest.options();
            y = forEachRotorSpikeTest.simulate(forEachRotorSpikeTest.buildModel(testCase.Folder, opts));
            expected = forEachRotorSpikeTest.matlabLoop(opts.pr, opts.pp, forEachRotorSpikeTest.Steps);
            testCase.verifyLessThanOrEqual(max(abs(y - expected), [], "all"), 1e-12);
            for i = 1:3
                testCase.verifyGreaterThan(max(abs(y(:, i) - y(:, i + 1))), 1, "rotors " + i + " and " + (i + 1) + " differ");
            end
        end

        function forEachMatchesMatlabLoop(testCase)
            % Criterion 5: 4000 steps, max abs difference <= 1e-12 against a plain MATLAB loop over the same function.
            opts = forEachRotorSpikeTest.options();
            y = forEachRotorSpikeTest.simulate(forEachRotorSpikeTest.buildModel(testCase.Folder, opts));
            expected = forEachRotorSpikeTest.matlabLoop(opts.pr, opts.pp, forEachRotorSpikeTest.Steps);
            testCase.verifySize(y, size(expected));
            testCase.verifyLessThanOrEqual(max(abs(y - expected), [], "all"), 1e-12);
            testCase.verifyGreaterThan(max(abs(expected(end, :) - expected(1, :))), 1, "the state really moved");
        end

        function fallbackBlockMatchesForEach(testCase)
            % Fallback A (one MATLAB Function block over the same function) gives the same numbers.
            opts = forEachRotorSpikeTest.options();
            yFor = forEachRotorSpikeTest.simulate(forEachRotorSpikeTest.buildModel(testCase.Folder, opts));
            alt = forEachRotorSpikeTest.options("name", "spike_foreach_b", "variant", "fallback");
            yAlt = forEachRotorSpikeTest.simulate(forEachRotorSpikeTest.buildModel(testCase.Folder, alt));
            testCase.verifyLessThanOrEqual(max(abs(yFor - yAlt), [], "all"), 1e-12);
        end

        function outputsAreLoggedAtTheForEachBoundary(testCase)
            % Criterion 7: signal logging on the For Each output port, plus the To Workspace sink on the same line.
            opts = forEachRotorSpikeTest.options();
            model = forEachRotorSpikeTest.buildModel(testCase.Folder, opts);
            set_param(model, "SignalLogging", "on", "SignalLoggingName", "logsout");
            out = sim(model);
            element = out.logsout.getElement("rotor_thrust");
            testCase.verifyNotEmpty(element);
            logged = squeeze(element.Values.Data);
            if size(logged, 2) ~= forEachRotorSpikeTest.RotorCount, logged = logged'; end
            testCase.verifyEqual(logged, forEachRotorSpikeTest.simulate(model), "AbsTol", 0);
            testCase.verifySize(logged, [forEachRotorSpikeTest.Steps, forEachRotorSpikeTest.RotorCount]);
        end

        function codeGenerationBuilds(testCase)
            % Criterion 6: Simulink Coder grt, code only (the sim target of #47, the model run in normal mode above, is
            % exercised by every other test). What the code must show with DefaultParameterBehavior Inlined:
            % p_rotor is partitioned (a constant table indexed by the iteration, values distinct per rotor) and
            % p_propulsion is folded (no field, enum or dead L0 constant left; the L1 constant is).
            testCase.assumeTrue(license("test", "MATLAB_Coder") == 1, "MATLAB Coder needed");
            testCase.assumeTrue(license("test", "Real-Time_Workshop") == 1 && license("checkout", "Real-Time_Workshop"), "Simulink Coder needed");
            pr = forEachRotorSpikeTest.defaultRotors();
            for i = 1:forEachRotorSpikeTest.RotorCount
                pr(i).thrust_scale = 1 + 0.1 * i;
                pr(i).time_constant_scale = 1 + 0.25 * i;
            end
            model = forEachRotorSpikeTest.buildModel(testCase.Folder, forEachRotorSpikeTest.options("pr", pr));
            set_param(model, "SystemTargetFile", "grt.tlc", "GenCodeOnly", "on", "GenerateReport", "off");
            % The code goes to Simulink.fileGenControl CodeGenFolder (a folder outside the repo since #95, not the
            % model's folder): point it at the test folder for this build and put the user's folder back.
            previous = Simulink.fileGenControl("getConfig");   % as in modelEquivalenceTest: "" stays the default
            testCase.addTeardown(@() Simulink.fileGenControl("set", "CodeGenFolder", previous.CodeGenFolder));
            Simulink.fileGenControl("set", "CodeGenFolder", char(testCase.Folder), "createDir", true);
            slbuild(char(model));
            folder = fullfile(char(testCase.Folder), char(model + "_grt_rtw"));
            code = @(suffix) regexprep(fileread(fullfile(folder, char(model + suffix))), "/\*.*?\*/", "");
            body = code(".c");
            generated = "";
            for file = [dir(fullfile(folder, "*.c")); dir(fullfile(folder, "*.h"))]'
                generated = generated + regexprep(string(fileread(fullfile(file.folder, file.name))), "/\*.*?\*/|//[^\n]*", "");
            end
            testCase.verifyNotEmpty(regexp(body, "ConstP\.\w*p_rotor\[ForEach_itr\]\.thrust_scale", "once"), "per-iteration read of the p_rotor table");
            testCase.verifyNotEmpty(regexp(body, "ConstP\.\w*p_rotor\[ForEach_itr\]\.time_constant_scale", "once"));
            table = regexp(code("_data.c"), "ConstP\s*=\s*\{(.*)\};", "tokens", "once");
            testCase.verifyNotEmpty(table, "constant table in the data file");
            values = str2double(regexp(string(table{1}), "[0-9.]+(?:[eE][-+]?\d+)?", "match"));
            expected = reshape([[pr.thrust_scale]; [pr.time_constant_scale]], 1, []);
            testCase.verifyEqual(values, expected, "AbsTol", 1e-12, "values of the table, in rotor order");
            testCase.verifyEmpty(regexp(generated, "use_speed_limit|p_propulsion", "once"), "p_propulsion folded in every generated file");
            testCase.verifyEmpty(regexp([body code("_data.c")], "SpikeLevel", "once"), "no use of the enum (its typedef stays in _types.h)");
            testCase.verifySubstring(body, "7.693722E-6", "the L1 constant is folded in");
            testCase.verifyEmpty(strfind(generated, "8.54858"), "the dead L0 branch is gone");
        end

        function runtimeAgainstSingleFunctionBlock(testCase)
            % Criterion 8: all numbers are reported. Only the ratio of For Each to the single MATLAB Function block
            % (same rotor stage in both) is asserted, with a wide margin (measured 8.3 to 8.6, threshold 2), so it
            % holds on any machine and in a fresh session. The base (no rotor stage) is printed, never asserted:
            % tAlt - tBase is only about 20 ms and flips sign with start-up cost (#109).
            % Same source, Selector and sink in all three models, no signal logging.
            steps = 200000;   % 50 s of simulated time, long enough that start-up noise is small
            timed = @(variant, name) forEachRotorSpikeTest.timeRun(testCase.Folder, ...
                forEachRotorSpikeTest.options("name", name, "variant", variant, "logging", false, "steps", steps), 3);
            tBase = timed("base", "spike_foreach_c");
            tFor = timed("foreach", "spike_foreach");
            tAlt = timed("fallback", "spike_foreach_b");
            ratioTotal = tFor / tAlt;
            ratioRotors = (tFor - tBase) / (tAlt - tBase);
            message = sprintf("runtime, normal mode, %d steps: base %.3f s, For Each %.3f s, one MATLAB Function block %.3f s; ratio of totals %.2f, ratio of rotor stages %.2f", ...
                steps, tBase, tFor, tAlt, ratioTotal, ratioRotors);
            testCase.log(1, message);
            fprintf("forEachRotorSpikeTest %s\n", message);
            testCase.verifyTrue(all(isfinite([tBase tFor tAlt])) && all([tBase tFor tAlt] > 0), "all runs timed with positive duration");
            testCase.verifyTrue(isfinite(ratioTotal), "total runtime ratio is finite");
            testCase.verifyGreaterThan(ratioTotal, 2, "For Each stays clearly slower than the single block (D33, fallback A)");
        end
    end

    methods (Static, Access = private)
        function t = timeRun(folder, opts, repeats)
            % Best of repeats of sim() minus the best of a short run of the same model (removes start-up cost).
            % Every run is warmed up once first.
            model = forEachRotorSpikeTest.buildModel(folder, opts);
            best = @(stopSteps) forEachRotorSpikeTest.bestOf(model, stopSteps, repeats);
            t = best(opts.steps) - best(100);
            close_system(model, 0);
            Simulink.data.dictionary.closeAll(char(opts.name + ".sldd"), "-discard");
            delete(fullfile(char(folder), char(opts.name + ".sldd")));
        end

        function t = bestOf(model, stopSteps, repeats)
            set_param(model, "StopTime", sprintf("%.17g", (stopSteps - 1) * forEachRotorSpikeTest.Dt));
            sim(model);
            t = inf;
            for k = 1:repeats, tic; sim(model); t = min(t, toc); end
        end
    end
end
