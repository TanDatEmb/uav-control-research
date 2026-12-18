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
    %   that is 3.3e-19 per step and 8e-14 over the 240000 steps of the coarse run (the fine run has 1/32 of the
    %   local error per step and twice the steps, 1/16 globally): negligible, also after the growth of a phase error into the
    %   position (order |a| T^2, about 1e-11 m). The measured difference is rounding.
    %   Rounding: about eps(|x|) per step and per component. With |pos| up to 4e3 m (4.5e-13 per step) the
    %   position difference over the 720000 steps of both runs is 4e-10 m for random signs and 3e-7 m if
    %   every error had the same sign; both are below the target. In q and w, rounding also turns into a
    %   slow phase drift, which is why the measured 5e-10 is above the plain sum of eps over 720000 steps (1.6e-10).
    %   Measured (scenario "tumbling" below, 2026-12-18): position 1.1e-8 m, quaternion 5e-10, body rate
    %   5e-10 rad/s, i.e. the targets leave a factor 88, 190 and 200. Calibration kept the targets: a
    %   tighter number would sit within a small factor of the rounding level and could flake on another CPU.
    %   Detection (10 s, same loop): Euler misses every target by a factor 1e3 to 7e3; a second-order
    %   midpoint integrator misses the position target by 1.2 (and more as time grows); RK4 uses 1e-5 of them.
    %   Never loosen these numbers to pass; ask the Advisor first.
    %
    % Contact-event scenarios (touch-down, hop, lift-off) use the separate class of ADR-0003 (D21): position
    % 1e-3 m, quaternion 2e-3, body rate 4 rad/s, h = 0.25 ms against h/2, about twice the worst measured
    % difference. The frozen numbers above stay for free flight, rest, and smooth motion in contact.

    properties (Constant)
        % Hover at 10 m up, level, at rest: force = m*g for the x500 mass 2.0643 kg in config/vehicle/rigid_body_params.
        Hover = struct("seed", 1, "duration_s", 1, ...
            "initial_state", [0; 0; -10; 0; 0; 0; 1; 0; 0; 0; 0; 0; 0], ...
            "force_body_N", [0; 0; -20.24394303076923], "torque_body_Nm", [0; 0; 0]);
        G = 9.80665;
        Dt = 0.25e-3;
        Tight = 8 * eps;
        PositionTol = 1e-6;
        QuaternionTol = 1e-7;
        RateTol = 1e-7;
        ContactPositionTol = 1e-3;   % ADR-0003 D21, contact-event class
        ContactQuaternionTol = 2e-3;
        ContactRateTol = 4;
    end

    properties (TestParameter)
        BadSeed = struct("negative", -1, "fraction", 1.5, "text", "1", "vector", [1 2], ...
            "missingValue", NaN, "logical", true, "tooLarge", 2^32, "zero", 0);
        BadField = struct( ...
            "textDuration", {{"duration_s", "1"}}, ...
            "zeroDuration", {{"duration_s", 0}}, ...
            "partialStep", {{"duration_s", 0.000125}}, ...
            "belowOneStep", {{"duration_s", 1e-19}}, ...
            "tooManySteps", {{"duration_s", 2501}}, ...
            "overflowingStepCount", {{"duration_s", 1e300}}, ...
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
            "tinyStepOverflow", {{"step_s", 1e-320}}, ...
            "nonUnitQuaternion", {{"initial_state", [0; 0; -10; 0; 0; 0; 2; 0; 0; 0; 0; 0; 0]}}, ...
            "zeroQuaternion", {{"initial_state", zeros(13, 1)}}, ...
            "unknownField", {{"time_constant", 2}}, ...
            "oldStubField", {{"noise_std", 0.01}}, ...
            "numericContactFlag", {{"ground_contact", 1}}, ...
            "textContactFlag", {{"ground_contact", "true"}}, ...
            "vectorContactFlag", {{"ground_contact", [true false]}});
        Valid = struct("smallestSeed", {{"seed", 1}}, "largestSeed", {{"seed", 2^32 - 1}}, ...
            "oddDuration", {{"duration_s", 1.00025}}, "halfStep", {{"step_s", 0.125e-3}}, ...
            "coarseStep", {{"step_s", 1e-3}}, "contactOff", {{"ground_contact", false}}, ...
            "contactOn", {{"ground_contact", true}});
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
            config = scenario_default().scenario_default;

            result = run_experiment(config);

            testCase.verifyEqual(result.state(1:6, end), config.initial_state(1:6), "AbsTol", 1e-9);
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

        function durationBelowOneStepErrors(testCase)
            % duration / step underflows to 0: zero steps must not run silently.
            config = testCase.Hover;
            config.duration_s = 1e-200;
            config.step_s = 1e200;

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
            testCase.verifyLessThan(dPos, testCase.PositionTol);
            testCase.verifyLessThan(dQuat, testCase.QuaternionTol);
            testCase.verifyLessThan(dRate, testCase.RateTol);
            % The scenario really moves, so the comparison is not trivial.
            testCase.verifyGreaterThan(max(vecnorm(fine.state(1:3, :))), 1e3);
            testCase.verifyGreaterThan(max(vecnorm(fine.state(11:13, :))), 1);
            % Normalisation: once per step, so |q| = 1 at every sample.
            testCase.verifyEqual(vecnorm(fine.state(7:10, :)), ones(1, size(fine.state, 2)), ...
                "AbsTol", testCase.Tight);
        end

        function disarmedVehicleRestsOnTheGroundForTenSeconds(testCase)
            % Issue #18 criterion 1 through run_experiment: no force, no torque, contact on.
            result = run_experiment(runExperimentTest.onGround(10, 0));

            testCase.verifyLessThan(max(vecnorm(result.state(4:6, :))), 1e-6);
            testCase.verifyLessThan(max(vecnorm(result.state(11:13, :))), 1e-6);
        end

        function withoutContactTheVehicleFallsThroughTheGround(testCase)
            config = runExperimentTest.onGround(1, 0);
            config.ground_contact = false;

            result = run_experiment(config);

            testCase.verifyGreaterThan(result.state(3, end), 4);   % 0.5 g t^2 = 4.9 m below the start
        end

        function contactIsOffWhenTheFieldIsOmitted(testCase)
            config = rmfield(runExperimentTest.onGround(1, 0), "ground_contact");

            result = run_experiment(config);

            testCase.verifyGreaterThan(result.state(3, end), 4, "falls through the ground plane");
        end

        function stepConvergenceHoldsForALowSpeedLevelDrop(testCase)
            % Issue #18 criterion 3, scoped (needs the Owner's sign-off, see the PR and decision issue): the frozen
            % tolerances of the free-flight test, unchanged, for a level 5 mm drop (impact 0.31 m/s, v*h = 0.08 mm,
            % inside the damping ramp of 0.1 mm) that touches down, settles, and rests for 1 s.
            % By symmetry the quaternion and rate differences are exactly 0: only the position tolerance is
            % exercised here; rotational contact convergence is NOT tested. Measured: position 1.6e-7 m
            % (6x margin). Harder impacts, tilted impacts and take-off exceed the frozen tolerances (recorded in the PR).
            config = runExperimentTest.onGround(1, 0.005);
            coarse = run_experiment(config);
            config.step_s = 0.125e-3;
            fine = run_experiment(config);

            [dPos, dQuat, dRate] = runExperimentTest.differences(coarse.state, fine.state(:, 1:2:end));

            testCase.verifyLessThan(dPos, testCase.PositionTol);
            testCase.verifyLessThan(dQuat, testCase.QuaternionTol);
            testCase.verifyLessThan(dRate, testCase.RateTol);
            testCase.verifyGreaterThan(max(fine.state(6, :)), 0.3, "the vehicle really lands at about 0.31 m/s");
            testCase.verifyLessThan(vecnorm(fine.state(4:6, end)), 1e-6, "settled");
        end

        function contactEventScenariosStayInsideTheAdr0003Class(testCase)
            % Issue #34 / ADR-0003 D21. Scenarios: tilted 0.3 m drop with a 0.2 rad roll (5 s), 0.5 m drop with
            % 0.1 m/s drift and 0.05 rad/s yaw (1 s), take-off at 1.05 W with a 5e-4 N m roll torque (1 s).
            % Each is run at h = 0.25 ms and 0.125 ms. The tilted drop exceeds the frozen free-flight tolerance on
            % the rate (1.96 rad/s against 1e-7): that is why the class exists; if contact ever becomes smooth
            % enough to pass the frozen numbers, this check fails and the ADR is to be tightened.
            params = rigid_body_params().rigid_body_params;
            weight = params.mass_kg * params.gravity_m_s2;
            tilted = runExperimentTest.onGround(5, 0.3);
            tilted.initial_state(7:10) = [cos(0.1); sin(0.1); 0; 0];
            drift = runExperimentTest.onGround(1, 0.5);
            drift.initial_state(4) = 0.1;
            drift.initial_state(13) = 0.05;
            takeoff = runExperimentTest.onGround(1, 0);
            takeoff.force_body_N = [0; 0; -1.05 * weight];
            takeoff.torque_body_Nm = [5e-4; 0; 0];
            scenarios = {tilted, drift, takeoff};
            names = ["tilted drop", "drop with drift and yaw", "take-off with roll torque"];

            for k = 1:numel(scenarios)
                config = scenarios{k};
                config.step_s = testCase.Dt;
                coarse = run_experiment(config);
                config.step_s = testCase.Dt / 2;
                fine = run_experiment(config);

                [dPos, dQuat, dRate] = runExperimentTest.differences(coarse.state, fine.state(:, 1:2:end));

                testCase.verifyLessThan(dPos, testCase.ContactPositionTol, names(k));
                testCase.verifyLessThan(dQuat, testCase.ContactQuaternionTol, names(k));
                testCase.verifyLessThan(dRate, testCase.ContactRateTol, names(k));
                % The intended event happens, so a zero difference cannot come from a scenario that does nothing.
                restHeight = coarse.state(3, 1) + 0.3 * (k == 1) + 0.5 * (k == 2);   % centre-of-mass z at rest on the ground (start z plus the drop height)
                if k <= 2
                    testCase.verifyGreaterThan(max(fine.state(6, :)), 2, names(k) + ": lands at several m/s");
                    testCase.verifyLessThan(vecnorm(fine.state(4:6, end)), 1e-3, names(k) + ": settled");
                    testCase.verifyEqual(fine.state(3, end), restHeight, "AbsTol", 1e-3, names(k) + ": at rest height");
                else
                    testCase.verifyLessThan(fine.state(3, end), coarse.state(3, 1) - 0.2, names(k) + ": lifts off by 0.2 m");
                end
                if k == 1
                    testCase.verifyGreaterThan(dRate, testCase.RateTol, "the frozen rate tolerance does not apply to a tilted impact");
                end
            end
        end

        function convergenceCheckAcceptsRk4AndRejectsLowerOrderIntegrators(testCase)
            % The same comparison over 10 s on a local loop. RK4 passes; Euler (first order) must fail the
            % frozen tolerances by two orders and midpoint (second order) must fail them too.
            config = runExperimentTest.tumbling(10);
            % Fixed generic vehicle (1.5 kg, diag(0.015, 0.015, 0.025)) that the 1.2 and 1e3 figures below were
            % measured with: the detection power of the tolerances must not move with the vehicle config.
            params = struct("mass_kg", 1.5, "inertia_kg_m2", diag([0.015 0.015 0.025]), "gravity_m_s2", 9.80665);
            F = config.force_body_N;
            T = config.torque_body_Nm;
            for integrator = ["rk4", "euler", "midpoint"]
                coarse = runExperimentTest.integrate(integrator, config.initial_state, F, T, testCase.Dt, 10, params);
                fine = runExperimentTest.integrate(integrator, config.initial_state, F, T, testCase.Dt / 2, 10, params);
                [dPos, dQuat, dRate] = runExperimentTest.differences(coarse, fine(:, 1:2:end));
                ratios = [dPos / testCase.PositionTol, dQuat / testCase.QuaternionTol, dRate / testCase.RateTol];
                if integrator == "rk4"
                    testCase.verifyLessThan(max(ratios), 1e-3, "rk4 must pass");   % measured 1e-5
                elseif integrator == "euler"
                    testCase.verifyGreaterThan(min(ratios), 100, "euler must fail every channel by two orders");   % measured 1e3 to 7e3
                else
                    testCase.verifyGreaterThan(max(ratios), 1, "midpoint must fail");   % position 1.2 at 10 s, grows with time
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
            q0 = frames.quatNormalize([0.9; 0.1; -0.2; 0.3]);
            config = struct("seed", 1, "duration_s", duration, ...
                "initial_state", [0; 0; -10; 1; 0; 0; q0; 0.5; -0.3; 0.8], ...
                "force_body_N", [0.5; -0.3; -14.7], "torque_body_Nm", [0.002; -0.001; 0.0005]);
        end

        function config = onGround(duration, dropHeight)
            % Level on the ground (feet resting), dropped from dropHeight [m], no force, contact on.
            p = rigid_body_params().rigid_body_params;
            c = ground_contact_params().ground_contact_params;
            x0 = plant.groundRestState(p, c);
            x0(3) = x0(3) - dropHeight;
            config = struct("seed", 1, "duration_s", duration, "initial_state", x0, ...
                "force_body_N", zeros(3, 1), "torque_body_Nm", zeros(3, 1), "ground_contact", true);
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
