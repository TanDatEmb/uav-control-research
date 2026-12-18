classdef runExperimentTest < matlab.unittest.TestCase
    % run_experiment: the rigid-body plant stepped at 0.25 ms, its inputs, and step convergence (ADR-0001 D6).
    %
    % Quaternion normalisation (issue #16): plant.rk4Step normalises q once after each full RK4 step, never
    % per stage and never in the derivative. run_experiment adds none of its own. Quaternions of two runs
    % are compared after sign alignment (frames.quatAlignSign), because q and -q are the same attitude.
    %
    % Step-convergence tolerances (frozen, equal to the ROADMAP initial targets): position 1e-6 m,
    % quaternion 1e-7, body rate 1e-7 rad/s, over 60 s, h = 0.25 ms against h/2 = 0.125 ms.
    %   Truncation: RK4 local error is about (w*h)^5/120 per unit state; with |w| <= 2.1 rad/s and h = 0.25 ms
    %   that is 1e-19 per step, 3e-14 over 240000 steps: negligible. The measured difference is rounding.
    %   Rounding: about eps*|x| per step, so with |pos| up to 4e3 m (8.7e-13 per step) the sum over 240000
    %   steps is 4e-10 (random walk) to 2e-7 (worst case), below the position target.
    %   Measured (scenario "tumbling" below, 2026-12-18): position 1.1e-8 m, quaternion 5e-10, body rate
    %   5e-10 rad/s, so the targets leave a factor 88, 190 and 200. The test asserts that a factor of at
    %   least 10 stays free, so a regression that eats the margin shows up before it reaches the target.
    %   Detection: over 10 s an Euler integrator in the same loop misses the targets by a factor 7e3 and a
    %   second-order midpoint integrator by 1.2 (and more as time grows); RK4 uses 1e-5 of them. Never loosen these numbers to pass; ask the Advisor first.

    properties (Constant)
        % Hover at 10 m up, level, at rest: force = m*g with the placeholder mass 1.5 kg.
        Hover = struct("seed", 1, "duration_s", 1, ...
            "initial_state", [0; 0; -10; 0; 0; 0; 1; 0; 0; 0; 0; 0; 0], ...
            "force_body_N", [0; 0; -14.709975], "torque_body_Nm", [0; 0; 0]);
        G = 9.80665;
        Dt = 0.25e-3;
        Tight = 8 * eps;
        PositionTol = 1e-6;
        QuaternionTol = 1e-7;
        RateTol = 1e-7;
        MarginFactor = 10;
    end

    properties (TestParameter)
        BadSeed = struct("negative", -1, "fraction", 1.5, "text", "1", "vector", [1 2], ...
            "missingValue", NaN, "logical", true, "tooLarge", 2^32, "zero", 0);
        BadField = struct( ...
            "textDuration", {{"duration_s", "1"}}, ...
            "zeroDuration", {{"duration_s", 0}}, ...
            "partialStep", {{"duration_s", 0.000125}}, ...
            "negativeDuration", {{"duration_s", -1}}, ...
            "slightlyOffGrid", {{"duration_s", 1 + 5e-10}}, ...
            "shortState", {{"initial_state", zeros(12, 1)}}, ...
            "rowState", {{"initial_state", [0 0 -10 0 0 0 1 0 0 0 0 0 0]}}, ...
            "nanState", {{"initial_state", [0; 0; NaN; 0; 0; 0; 1; 0; 0; 0; 0; 0; 0]}}, ...
            "complexState", {{"initial_state", [0; 0; -10; 0; 0; 0; 1; 0; 0; 0; 0; 0; 1i]}}, ...
            "sparseState", {{"initial_state", sparse([0; 0; -10; 0; 0; 0; 1; 0; 0; 0; 0; 0; 0])}}, ...
            "shortForce", {{"force_body_N", [0; 0]}}, ...
            "infiniteForce", {{"force_body_N", [0; 0; -Inf]}}, ...
            "textForce", {{"force_body_N", "abc"}}, ...
            "shortTorque", {{"torque_body_Nm", [0; 0]}}, ...
            "nanTorque", {{"torque_body_Nm", [0; NaN; 0]}}, ...
            "integerTorque", {{"torque_body_Nm", int32([0; 0; 0])}}, ...
            "zeroStep", {{"step_s", 0}}, ...
            "negativeStep", {{"step_s", -0.25e-3}}, ...
            "textStep", {{"step_s", "0.00025"}}, ...
            "stepNotDividingDuration", {{"step_s", 0.3e-3}}, ...
            "unknownField", {{"time_constant", 2}}, ...
            "oldStubField", {{"noise_std", 0.01}});
        Valid = struct("smallestSeed", {{"seed", 1}}, "largestSeed", {{"seed", 2^32 - 1}}, ...
            "oddDuration", {{"duration_s", 1.00025}}, "halfStep", {{"step_s", 0.125e-3}}, ...
            "coarseStep", {{"step_s", 1e-3}});
        Field = {"seed", "duration_s", "initial_state", "force_body_N", "torque_body_Nm"};
    end

    methods (TestClassSetup)
        function addProjectFolders(testCase)
            root = fileparts(fileparts(mfilename("fullpath")));
            testCase.applyFixture(matlab.unittest.fixtures.PathFixture(fullfile(root, "src")));
            testCase.applyFixture(matlab.unittest.fixtures.PathFixture(fullfile(root, "config", "vehicle")));
        end
    end

    methods (Test)
        function returnsTimeStateAndConfig(testCase)
            result = run_experiment(testCase.Hover);

            testCase.verifyEqual(sort(string(fieldnames(result))), ["config"; "state"; "time_s"]);
            testCase.verifyEqual(size(result.state), [13, 4001]);
            testCase.verifyEqual(size(result.time_s), [1, 4001]);
            testCase.verifyEqual(result.config, testCase.Hover);
            testCase.verifyEqual(result.state(:, 1), testCase.Hover.initial_state);
        end

        function defaultStepIsAQuarterMillisecond(testCase)
            result = run_experiment(testCase.Hover);

            testCase.verifyEqual(result.time_s(end), 1, "AbsTol", testCase.Tight);
            testCase.verifyEqual(diff(result.time_s), 0.25e-3 * ones(1, 4000), "AbsTol", 1e-15);
        end

        function stepCanBeSetInTheConfig(testCase)
            config = testCase.Hover;
            config.step_s = 0.125e-3;

            result = run_experiment(config);

            testCase.verifyEqual(size(result.state, 2), 8001);
            testCase.verifyEqual(result.time_s(2), 0.125e-3, "AbsTol", 1e-15);
        end

        function defaultScenarioHoversAtRest(testCase)
            result = run_experiment(testCase.Hover);

            testCase.verifyEqual(result.state(1:6, end), testCase.Hover.initial_state(1:6), "AbsTol", 1e-9);
            testCase.verifyEqual(result.state(11:13, end), zeros(3, 1), "AbsTol", 1e-12);
            testCase.verifyEqual(result.state(7:10, end), [1; 0; 0; 0], "AbsTol", 1e-12);
        end

        function freeFallFollowsTheAnalyticLaw(testCase)
            config = testCase.Hover;
            config.force_body_N = zeros(3, 1);
            config.initial_state(3) = 0;

            result = run_experiment(config);

            testCase.verifyEqual(result.state(3, end), 0.5 * testCase.G * 1^2, "RelTol", 1e-9);
            testCase.verifyEqual(result.state(6, end), testCase.G * 1, "RelTol", 1e-9);
        end

        function massComesFromTheVehicleConfig(testCase)
            % Acceleration under a body force is F/m: the mass in config/vehicle sets the response.
            config = testCase.Hover;
            config.force_body_N = [3; 0; 0];   % level attitude: body x = world north; no gravity share on x
            config.initial_state(3) = 0;
            mass = rigid_body_params().rigid_body_params.mass_kg;

            result = run_experiment(config);

            testCase.verifyEqual(result.state(4, end), 3 / mass * 1, "RelTol", 1e-9);
        end

        function resultIsIdenticalForTheSameConfig(testCase)
            testCase.verifyTrue(isequal(run_experiment(testCase.Hover), run_experiment(testCase.Hover)));
        end

        function truthDoesNotDependOnTheSeed(testCase)
            % The plant has no random source; the seed is reserved for the sensors of a later milestone.
            other = testCase.Hover;
            other.seed = 2;

            first = run_experiment(testCase.Hover);
            second = run_experiment(other);

            testCase.verifyEqual(first.state, second.state);
        end

        function globalRandomStreamIsUntouched(testCase)
            original = rng;
            testCase.addTeardown(@() rng(original));
            rng(12345);   % a state no run of the plant leaves behind
            before = rng;

            run_experiment(testCase.Hover);

            testCase.verifyEqual(rng, before);
        end

        function pathIsRestoredAfterTheRun(testCase)
            before = path;

            run_experiment(testCase.Hover);

            testCase.verifyEqual(path, before);
        end

        function runsWithoutSrcAndVehicleFoldersOnThePath(testCase)
            % The MATLAB Project path holds config, icd and tools only: run_experiment adds what it needs.
            root = repoRoot();
            folders = [fullfile(root, "src"), fullfile(root, "config", "vehicle")];
            rmpath(folders{:});
            testCase.addTeardown(@() addpath(folders{:}));
            testCase.assertEmpty(which("rigid_body_params"));

            result = run_experiment(testCase.Hover);

            testCase.verifyEqual(size(result.state), [13, 4001]);
            testCase.verifyEmpty(which("rigid_body_params"));
        end

        function invalidSeedErrors(testCase, BadSeed)
            config = testCase.Hover;
            config.seed = BadSeed;

            testCase.verifyError(@() run_experiment(config), "run_experiment:seed");
        end

        function invalidFieldErrors(testCase, BadField)
            config = testCase.Hover;
            config.(BadField{1}) = BadField{2};

            testCase.verifyError(@() run_experiment(config), "run_experiment:config");
        end

        function missingFieldErrors(testCase, Field)
            if Field == "seed"
                expected = "run_experiment:seed";
            else
                expected = "run_experiment:config";
            end
            config = rmfield(testCase.Hover, Field);

            testCase.verifyError(@() run_experiment(config), expected);
        end

        function nonStructConfigErrors(testCase)
            for bad = {1, struct([]), [testCase.Hover, testCase.Hover]}
                testCase.verifyError(@() run_experiment(bad{1}), "run_experiment:config");
            end
        end

        function nonUnitQuaternionIsRejected(testCase)
            config = testCase.Hover;
            config.initial_state(7:10) = [2; 0; 0; 0];

            testCase.verifyError(@() run_experiment(config), "plant:quaternion");
        end

        function boundaryValuesAreAccepted(testCase, Valid)
            config = testCase.Hover;
            config.(Valid{1}) = Valid{2};

            result = run_experiment(config);

            step = 0.25e-3;
            if isfield(config, "step_s")
                step = config.step_s;
            end
            testCase.verifyNumElements(result.time_s, round(config.duration_s / step) + 1);
        end

        function runningWritesNoFile(testCase)
            repo = repoRoot();
            startDir = pwd;
            testCase.addTeardown(@() cd(startDir));
            cd(repo);
            before = fileListing(repo);

            run_experiment(testCase.Hover);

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
            testCase.verifyNumElements(result.time_s, ...
                round(entries.scenario_default.duration_s / 0.25e-3) + 1);
        end

        function stepConvergenceHoldsOver60Seconds(testCase)
            config = runExperimentTest.tumbling(60);
            coarse = run_experiment(config);
            config.step_s = 0.125e-3;
            fine = run_experiment(config);

            [dPos, dQuat, dRate] = runExperimentTest.differences(coarse.state, fine.state(:, 1:2:end));

            testCase.verifyEqual(coarse.time_s, fine.time_s(1:2:end), "AbsTol", 1e-9);
            testCase.verifyLessThan(dPos, testCase.PositionTol / testCase.MarginFactor);
            testCase.verifyLessThan(dQuat, testCase.QuaternionTol / testCase.MarginFactor);
            testCase.verifyLessThan(dRate, testCase.RateTol / testCase.MarginFactor);
            % The scenario really moves, so the comparison is not trivial.
            testCase.verifyGreaterThan(max(vecnorm(fine.state(1:3, :))), 1e3);
            testCase.verifyGreaterThan(max(vecnorm(fine.state(11:13, :))), 1);
            % Normalisation: once per step, so |q| = 1 at every sample.
            testCase.verifyEqual(vecnorm(fine.state(7:10, :)), ones(1, size(fine.state, 2)), ...
                "AbsTol", testCase.Tight);
        end

        function convergenceCheckAcceptsRk4AndRejectsLowerOrderIntegrators(testCase)
            % The same comparison over 10 s on a local loop. RK4 passes; Euler (first order) must fail the
            % frozen tolerances by two orders and midpoint (second order) must fail them too.
            config = runExperimentTest.tumbling(10);
            params = rigid_body_params().rigid_body_params;
            F = config.force_body_N;
            T = config.torque_body_Nm;
            for integrator = ["rk4", "euler", "midpoint"]
                coarse = runExperimentTest.integrate(integrator, config.initial_state, F, T, testCase.Dt, 10, params);
                fine = runExperimentTest.integrate(integrator, config.initial_state, F, T, testCase.Dt / 2, 10, params);
                [dPos, dQuat, dRate] = runExperimentTest.differences(coarse, fine(:, 1:2:end));
                ratio = max([dPos / testCase.PositionTol, dQuat / testCase.QuaternionTol, dRate / testCase.RateTol]);
                if integrator == "rk4"
                    testCase.verifyLessThan(ratio, 1 / testCase.MarginFactor, "rk4 must pass");
                elseif integrator == "euler"
                    testCase.verifyGreaterThan(ratio, 100, "euler must fail by two orders");   % measured 7e3
                else
                    testCase.verifyGreaterThan(ratio, 1, "midpoint must fail");   % measured 1.2 at 10 s, grows with time
                end
            end
        end

        function signAlignmentIsNeededForTheComparison(testCase)
            % q and -q are one attitude: without alignment the difference is 2, with it 0.
            q = [0.5; 0.5; 0.5; 0.5];
            x = [zeros(6, 1); q; zeros(3, 1)];
            y = [zeros(6, 1); -q; zeros(3, 1)];

            [~, dQuat] = runExperimentTest.differences(x, y);

            testCase.verifyEqual(dQuat, 0, "AbsTol", testCase.Tight);
            testCase.verifyEqual(max(vecnorm(x(7:10, :) - y(7:10, :))), 2, "AbsTol", testCase.Tight);
        end
    end

    methods (Static)
        function config = tumbling(duration)
            q0 = [0.9; 0.1; -0.2; 0.3] / norm([0.9; 0.1; -0.2; 0.3]);
            config = struct("seed", 1, "duration_s", duration, ...
                "initial_state", [0; 0; -10; 1; 0; 0; q0; 0.5; -0.3; 0.8], ...
                "force_body_N", [0.5; -0.3; -14.7], "torque_body_Nm", [0.002; -0.001; 0.0005]);
        end

        function [dPos, dQuat, dRate] = differences(a, b)
            qa = frames.quatAlignSign(a(7:10, :), b(7:10, :));
            dPos = max(vecnorm(a(1:3, :) - b(1:3, :)));
            dQuat = max(vecnorm(qa - b(7:10, :)));
            dRate = max(vecnorm(a(11:13, :) - b(11:13, :)));
        end

        function X = integrate(integrator, x, F, T, h, duration, params)
            n = round(duration / h);
            X = zeros(13, n + 1);
            X(:, 1) = x;
            for k = 1:n
                switch integrator
                    case "rk4"
                        x = plant.rk4Step(x, F, T, h, params);
                    case "euler"
                        x = x + h * plant.rigidBodyDerivative(x, F, T, params);
                        x(7:10) = x(7:10) / norm(x(7:10));
                    case "midpoint"
                        k1 = plant.rigidBodyDerivative(x, F, T, params);
                        k2 = plant.rigidBodyDerivative(x + h / 2 * k1, F, T, params);
                        x = x + h * k2;
                        x(7:10) = x(7:10) / norm(x(7:10));
                end
                X(:, k + 1) = x;
            end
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
