classdef modelRebuildTest < matlab.unittest.TestCase
    % The gate of ADR-0006 D52 (issue #354): in one session, after other values were flown, a flight with another p or another
    % mission equals tools/run_loop.m with the limits of modelEquivalenceTest and builds no block. A changed function in src/ is
    % built again: that is the work of Simulink and was checked by hand (issue #354).
    % Needs the project open (bus types and selectors from model_data.sldd).

    properties (TestParameter)
        change = struct( ...
            "mass", struct("mass_factor", 1.137), ...
            "inertia", struct("inertia_factor", 1.213), ...
            "motor_lag", struct("motor_params", "motor_params_lag_35ms"), ...
            "command_delay", struct("command_delay_s", 0.00325), ...
            "motor_tilt", struct("motor_tilt_deg", [2.1 1.3 2.1 1.3], "motor_tilt_error_deg", 0.3), ...
            "level", struct("levels", struct("propeller", propulsion.PropellerModel.gzFull, ...
            "body_aero", aero.BodyAeroModel.quadraticDrag)))
    end

    properties
        File
        Cache
    end

    methods (TestClassSetup)
        function setUp(testCase)
            root = string(fileparts(fileparts(mfilename("fullpath"))));
            testCase.File = fullfile(root, "models", modelEquivalenceTest.Model + ".slx");
            for folder = ["src", "tools", "tests", "config", "config/vehicle", "config/alloc", "config/ctrl", ...
                    "config/estimator", "config/profiles", "config/env", "config/power", "config/scenario"]
                testCase.applyFixture(matlab.unittest.fixtures.PathFixture(fullfile(root, folder)));
            end
            % An empty cache folder of its own: files of an earlier session would hide a build.
            testCase.Cache = string(testCase.applyFixture(matlab.unittest.fixtures.TemporaryFolderFixture).Folder);
            previous = Simulink.fileGenControl("getConfig");
            testCase.addTeardown(@() Simulink.fileGenControl("set", "CacheFolder", previous.CacheFolder, ...
                "CodeGenFolder", previous.CodeGenFolder));
            testCase.addTeardown(@() modelEquivalenceTest.close());
            modelEquivalenceTest.close();
            Simulink.fileGenControl("set", "CacheFolder", testCase.Cache, "CodeGenFolder", testCase.Cache);
            % A flight that starts in the air and a mission once: their fields in k differ, so two blocks are built for each.
            run_flight(modelVariantTest.moving(), testCase.File);
            run_flight(modelRebuildTest.mission(0.2), testCase.File);
            testCase.assertGreaterThan(numel(testCase.built()), 40, "the build files are counted where Simulink writes them");
        end
    end

    methods (Static)
        function cfg = mission(yaw_rad, count)
            % The example mission up to 6 s, its second segment (1 m north) from 4 s on; yaw_rad of the first segment, count
            % of the segments (default all).
            m = mission_step_responses();
            m.segments(2).start_s = 4;
            m.segments(1).yaw_rad = yaw_rad;
            if nargin > 1, m.segments = m.segments(1:count); end
            cfg = mission_config(m);
            cfg.duration_s = 6;
        end
    end

    methods
        function files = built(testCase)
            % Name and time of every file that holds a built block.
            list = [dir(fullfile(testCase.Cache, "slprj", "**", "*.l")); dir(fullfile(testCase.Cache, "**", "*." + mexext))];
            files = string({list.name}) + compose(" %.9f", [list.datenum]);
        end

        function verifyNoBuild(testCase, cfg, reference, name, fly)
            % reference: the flight without the change, flown in this session. Its commands differ from those of the changed flight
            % by at least 0.01 rad/s, far above the limit, so a model that keeps the old p or mission fails. fly: another way to
            % fly the model than tools/run_flight.m.
            if nargin < 5, fly = @(cfg) run_flight(cfg, testCase.File); end
            before = testCase.built();
            [a, ev] = run_loop(cfg);
            b = fly(cfg);
            modelEquivalenceTest.verifySplit(testCase, name, a, ev, b, false, [3e-7, 3e-3]);
            [~, command] = modelEquivalenceTest.differences(a, reference);
            testCase.verifyGreaterThan(max(command), 0.01, name + " changes the flight, rad/s");
            testCase.verifyEmpty(setdiff(testCase.built(), before), name + ": no block is built");
        end
    end

    methods (Test)
        function anotherValueNeedsNoBuild(testCase, change)
            cfg = modelVariantTest.moving();
            for name = string(fieldnames(change))', cfg.(name) = change.(name); end
            testCase.verifyNoBuild(cfg, run_loop(modelVariantTest.moving()), strjoin(string(fieldnames(change)), ", "));
        end

        function anotherRotorPositionNeedsNoBuild(testCase)
            % A vehicle file with a longer arm hides the one of the repository: plant and allocator both take it from there. The
            % vehicle turns, so a longer arm needs smaller differences between the motors.
            reference = run_loop(modelVariantTest.moving());
            text = string(fileread(which("rigid_body_params")));
            moved = replace(text, "armXy = 0.174;", "armXy = 0.191;");
            testCase.assertNotEqual(moved, text);
            folder = testCase.applyFixture(matlab.unittest.fixtures.TemporaryFolderFixture).Folder;
            writelines(moved, fullfile(folder, "rigid_body_params.m"));
            testCase.applyFixture(matlab.unittest.fixtures.PathFixture(folder));
            cfg = modelVariantTest.moving();
            p = models.loopSetup(cfg);
            testCase.verifyEqual([p.rotor(1).position_frd_m(1), p.alloc.CA_ROTOR0_PX, p.alloc.CA_ROTOR3_PX], [0.191 0.191 -0.191]);
            testCase.verifyNoBuild(cfg, reference, "rotor positions", @(cfg) flyLoopSetup(cfg, testCase.File));
        end

        function aParameterSetByHandActs(testCase)
            % p as a plain struct and no p_mode: InitFcn makes p tunable and takes p_mode from it (tools/settings_follow.m).
            cfg = modelVariantTest.moving();
            cfg.mass_factor = 1.071;
            expected = run_flight(cfg, testCase.File);
            before = testCase.built();
            workspace = get_param(modelEquivalenceTest.Model, "ModelWorkspace");
            testCase.addTeardown(@() modelEquivalenceTest.close());   % without the changed workspace
            [p, ic, ~, k] = models.firstFlightSetup(cfg);
            testCase.assertNotEqual(getVariable(workspace, "p_mode"), models.pMode(p), "the open model flies the first flight");
            assignin(workspace, "p", p);
            assignin(workspace, "ic", models.tunableIc(ic));
            assignin(workspace, "k", models.tunable(k));
            out = sim(modelEquivalenceTest.Model, "StopTime", "1");
            testCase.verifyEqual(getVariable(workspace, "p_mode"), models.pMode(p));
            testCase.verifyClass(getVariable(workspace, "p"), "Simulink.Parameter");
            log = flight_log(out, p, ic);
            testCase.verifyEqual(log.state, expected.state);
            testCase.verifyEmpty(setdiff(testCase.built(), before));
        end

        function theControllerKeepsItsNominalMass(testCase)
            [p, ~, ~, k] = models.loopSetup(modelVariantTest.moving());
            cfg = modelVariantTest.moving();
            cfg.mass_factor = 1.137;
            [q, ~, ~, l] = models.loopSetup(cfg);
            testCase.verifyEqual(q.mass_properties.mass_kg, 1.137 * p.mass_properties.mass_kg, "RelTol", 1e-15);
            testCase.verifyEqual(rmfield(q, "mass_properties"), rmfield(p, "mass_properties"), "only the plant gets the new mass");
            testCase.verifyEqual(l, k, "gains and MPC_THR_HOVER stay");
        end

        function anotherMissionNeedsNoBuild(testCase)
            reference = run_loop(modelRebuildTest.mission(0.2));
            testCase.verifyNoBuild(testCase.mission(0.337), reference, "another setpoint");
            testCase.verifyNoBuild(testCase.mission(0.2, 1), reference, "without the step at 4 s");
        end

        function aRejectedRunUnderFastRestartLeavesMatlabAlive(testCase)
            % A block state whose size came from the tunable p made MATLAB R2025b exit here ("double free", command_link).
            cfg = modelVariantTest.moving();
            run_flight(cfg, testCase.File);
            workspace = get_param(modelEquivalenceTest.Model, "ModelWorkspace");
            testCase.addTeardown(@() modelEquivalenceTest.close());   % without the changed workspace
            [p, ic, ~, k] = models.firstFlightSetup(cfg);
            assignin(workspace, "p", models.tunable(p));
            assignin(workspace, "p_mode", models.pMode(p));
            assignin(workspace, "ic", models.tunableIc(ic));
            assignin(workspace, "k", models.tunable(k));
            testCase.addTeardown(@() set_param(modelEquivalenceTest.Model, "FastRestart", "off"));
            set_param(modelEquivalenceTest.Model, "FastRestart", "on");
            in = flight_input(cfg, testCase.File);
            first = sim_flight(in).logsout.get("actuator_outputs").Values;
            bad = in.setModelParameter("StopTime", "-1");
            for i = 1:3
                testCase.verifyError(@() sim_flight(bad), ?MException);
                testCase.verifyEqual(sim_flight(in).logsout.get("actuator_outputs").Values, first, "run after rejection " + i);
            end
        end

        function theFiniteWindOfTheModelBlowsAsTheOneOfTheConfig(testCase)
            % NaN and Inf of environment_params stop code generation, so models.tunable replaces them.
            cfg = modelVariantTest.moving();
            cfg.environment = environment_params().environment_params;
            cfg.environment.level.wind = env.WindModel.dryden;
            cfg.environment.wind_ned_m_s = [6.7; -3.1; 0];
            cfg.environment.gust_ned_m_s = [2; 1; 0.5];
            cfg.environment.gust_length_m = 0.7;
            cfg.seed = 3;
            given = models.loopSetup(cfg);
            flown = models.tunable(given).Value;
            testCase.assertTrue(isnan(given.environment.wind_speed_20ft_m_s) && isinf(given.environment.gust_hold_m));
            testCase.verifyEmpty(nonfinite(flown, "p"));
            back = flown;   % nothing else changes
            back.environment.wind_speed_20ft_m_s = NaN;
            back.environment.gust_hold_m = Inf;
            testCase.verifyEqual(back, given);
            noise = env.windWhiteNoise(3, 2000);
            [a, b] = deal(env.drydenStepInit());
            for i = 1:size(noise, 2)
                x = [0; 0; -5 - i / 500; 0; 0; 0; 1; zeros(6, 1)];
                [windA, a] = plant.windStep(x, noise(:, i), a, given.environment, 0, given.dt1);
                [windB, b] = plant.windStep(x, noise(:, i), b, flown.environment, 0, given.dt1);
                testCase.assertEqual(windB, windA, "bit for bit, step " + i);
            end
            testCase.verifyGreaterThan(a.gust_distance_m, 2 * cfg.environment.gust_length_m, "the gust was flown through");
        end

        function everyBlockTakesPAsATunableValue(testCase)
            % p in the blocks is tunable, p_mode is the only constant, and a workspace filled by hand agrees with p.
            load_system(testCase.File);
            charts = sfroot().find("-isa", "Stateflow.EMChart");
            charts = charts(startsWith(string({charts.Path}), modelEquivalenceTest.Model + "/"));
            constant = strings(1, 0);
            for chart = reshape(charts, 1, [])
                for data = reshape(chart.find("-isa", "Stateflow.Data", "Scope", "Parameter", "Tunable", false), 1, [])
                    constant(end + 1) = regexp(string(chart.Path), "[^/]+$", "match", "once") + " " + data.Name; %#ok<AGROW>
                end
            end
            testCase.verifyEqual(sort(constant), ["flight_sequencer p_mode", "mc_pos_control p_mode"]);
            workspace = get_param(modelEquivalenceTest.Model, "ModelWorkspace");
            testCase.verifyEqual(getVariable(workspace, "p_mode"), models.pMode(model_p(modelEquivalenceTest.Model)));
            testCase.verifyEqual(model_p(modelEquivalenceTest.Model), models.firstFlightSetup());
        end
    end
end

function found = nonfinite(value, at)
    % The numeric fields of a struct that hold NaN or Inf.
    found = strings(1, 0);
    if isstruct(value)
        for i = 1:numel(value)
            for name = string(fieldnames(value))', found = [found, nonfinite(value(i).(name), at + "." + name)]; end %#ok<AGROW>
        end
    elseif isnumeric(value) && ~all(isfinite(value), "all")
        found = at;
    end
end

function log = flyLoopSetup(cfg, file)
    % The model with p, ic and k of models.loopSetup, which takes the vehicle file from the path. tools/flight_input.m always takes
    % the one of the repository (models.firstFlightSetup).
    in = flight_input(cfg, file);
    [p, ic, ~, k] = models.loopSetup(cfg);
    model = in.ModelName;
    in = in.setVariable("p", models.tunable(p), "Workspace", model);
    in = in.setVariable("p_mode", models.pMode(p), "Workspace", model);
    in = in.setVariable("ic", models.tunableIc(ic), "Workspace", model);
    in = in.setVariable("k", models.tunable(k), "Workspace", model);
    log = flight_log(sim_flight(in), p, ic);
end
