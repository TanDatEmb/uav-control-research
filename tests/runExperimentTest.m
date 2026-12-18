classdef runExperimentTest < matlab.unittest.TestCase
    % run_experiment: the stub plant dx/dt = -x/tau, its seeded noise and its inputs.

    properties (Constant)
        Config = struct("seed", 1, "duration_s", 1, "time_constant_s", 0.5, ...
            "initial_state", 1, "noise_std", 0.01);
        % RK4 at dt/tau <= 0.002 has a global error below 1e-13; a wrong h^4 term gives 6e-11.
        Tolerance = 1e-12;
    end

    properties (TestParameter)
        Plant = struct("decay", [1, 0.5, 1], "slowNegative", [-3, 2, 4]);  % x0, tau_s, duration_s
        BadSeed = struct("negative", -1, "fraction", 1.5, "text", "1", "vector", [1 2], ...
            "missingValue", NaN, "logical", true, "tooLarge", 2^32, "zero", 0);
        BadField = struct( ...
            "textDuration", {{"duration_s", "1"}}, ...
            "zeroDuration", {{"duration_s", 0}}, ...
            "partialStep", {{"duration_s", 0.0105}}, ...
            "negativeTimeConstant", {{"time_constant_s", -1}}, ...
            "timeConstantBelowStep", {{"time_constant_s", 1e-4}}, ...
            "integerTimeConstant", {{"time_constant_s", int32(1)}}, ...
            "infiniteState", {{"initial_state", Inf}}, ...
            "negativeNoise", {{"noise_std", -0.1}}, ...
            "negativeDuration", {{"duration_s", -1}}, ...
            "slightlyOffGrid", {{"duration_s", 1 + 5e-10}}, ...
            "complexState", {{"initial_state", 1 + 1i}}, ...
            "sparseState", {{"initial_state", sparse(1)}}, ...
            "unknownField", {{"time_constant", 2}});
        NoiseStd = {0.01, 2};
        Valid = struct("shortestTimeConstant", {{"time_constant_s", 0.001}}, ...
            "smallestSeed", {{"seed", 1}}, "largestSeed", {{"seed", 2^32 - 1}}, ...
            "oddDuration", {{"duration_s", 1.001}});
        Field = {"duration_s", "time_constant_s", "initial_state", "noise_std"};
    end

    methods (Test)
        function returnsTimeStateAndConfig(testCase)
            result = run_experiment(testCase.Config);

            testCase.verifyEqual(sort(string(fieldnames(result))), ["config"; "state"; "time_s"]);
            testCase.verifyEqual(result.config, testCase.Config);
            testCase.verifyEqual(result.time_s, (0:1000)' * 0.001);
            testCase.verifySize(result.state, [1001, 1]);
        end

        function stateMatchesTheAnalyticSolution(testCase, Plant)
            config = testCase.Config;
            config.initial_state = Plant(1);
            config.time_constant_s = Plant(2);
            config.duration_s = Plant(3);
            config.noise_std = 0;

            result = run_experiment(config);

            time = (0:round(Plant(3) / 0.001))' * 0.001;   % independent of the result
            expected = Plant(1) * exp(-time / Plant(2));
            testCase.assertEqual(result.time_s, time, "AbsTol", testCase.Tolerance);
            testCase.verifyEqual(result.state, expected, "AbsTol", testCase.Tolerance);
        end

        function sameSeedGivesIdenticalResults(testCase)
            first = run_experiment(testCase.Config);
            second = run_experiment(testCase.Config);

            testCase.verifyTrue(isequal(first, second));
        end

        function differentSeedGivesDifferentStates(testCase)
            other = testCase.Config;
            other.seed = 2;

            first = run_experiment(testCase.Config);
            second = run_experiment(other);

            testCase.verifyNotEqual(first.state, second.state);
        end

        function noiseHasTheConfiguredSizeAndNoBias(testCase, NoiseStd)
            noisy = testCase.Config;
            noisy.noise_std = NoiseStd;
            clean = testCase.Config;
            clean.noise_std = 0;

            noise = run_experiment(noisy).state - run_experiment(clean).state;

            testCase.verifyEqual(std(noise), NoiseStd, "RelTol", 0.1);
            testCase.verifyEqual(mean(noise), 0, "AbsTol", 4 * NoiseStd / sqrt(numel(noise)));
        end

        function globalRandomStreamIsUntouched(testCase)
            original = rng;
            testCase.addTeardown(@() rng(original));
            rng(12345);   % a state no run of the plant leaves behind
            before = rng;

            run_experiment(testCase.Config);

            testCase.verifyEqual(rng, before);
        end

        function invalidSeedErrors(testCase, BadSeed)
            config = testCase.Config;
            config.seed = BadSeed;

            testCase.verifyError(@() run_experiment(config), "run_experiment:seed");
        end

        function missingSeedErrors(testCase)
            config = rmfield(testCase.Config, "seed");

            testCase.verifyError(@() run_experiment(config), "run_experiment:seed");
        end

        function invalidFieldErrors(testCase, BadField)
            config = testCase.Config;
            config.(BadField{1}) = BadField{2};

            testCase.verifyError(@() run_experiment(config), "run_experiment:config");
        end

        function missingFieldErrors(testCase, Field)
            config = rmfield(testCase.Config, Field);

            testCase.verifyError(@() run_experiment(config), "run_experiment:config");
        end

        function nonStructConfigErrors(testCase)
            for bad = {1, struct([]), [testCase.Config, testCase.Config]}
                testCase.verifyError(@() run_experiment(bad{1}), "run_experiment:config");
            end
        end

        function boundaryValuesAreAccepted(testCase, Valid)
            config = testCase.Config;
            config.(Valid{1}) = Valid{2};

            result = run_experiment(config);

            testCase.verifyNumElements(result.state, round(config.duration_s / 0.001) + 1);
        end

        function runningWritesNoFile(testCase)
            repo = repoRoot();
            startDir = pwd;
            testCase.addTeardown(@() cd(startDir));
            cd(repo);
            before = fileListing(repo);

            run_experiment(testCase.Config);

            testCase.verifyEqual(fileListing(repo), before);
        end

        function projectProvidesTheExampleScenario(testCase)
            repo = repoRoot();
            project = matlab.project.rootProject;
            if isempty(project)
                project = openProject(repo);
                testCase.addTeardown(@() close(project));
            end

            testCase.verifyTrue(ismember(fullfile(repo, "config"), [project.ProjectPath.File]));
            testCase.verifyEqual(string(which("scenario_default")), ...
                fullfile(repo, "config", "scenario_default.m"));
            entries = scenario_default();
            testCase.assertTrue(isstruct(entries) && isscalar(entries));
            testCase.assertEqual(string(fieldnames(entries)), "scenario_default");
            result = run_experiment(entries.scenario_default);
            testCase.verifyNumElements(result.state, ...
                round(entries.scenario_default.duration_s / 0.001) + 1);
        end
    end
end

function repo = repoRoot()
repo = string(fileparts(fileparts(mfilename("fullpath"))));
end

function listing = fileListing(repo)
files = dir(fullfile(repo, "**", "*"));
files = files(~ismember({files.name}, {'.', '..'}));
paths = string(fullfile({files.folder}, {files.name}))';
inGit = contains(paths + filesep, filesep + ".git" + filesep);
sizes = [files.bytes]';
times = [files.datenum]';
times([files.isdir]) = 0;   % a folder's time changes with .git activity
listing = sort(compose("%s %d %.17g", paths(~inGit), sizes(~inGit), times(~inGit)));
end
