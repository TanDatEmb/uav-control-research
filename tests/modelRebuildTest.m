classdef modelRebuildTest < matlab.unittest.TestCase
    % The gate of ADR-0006 D52 (issue #354): in one session, after other values were flown, a flight with another p or another
    % mission equals tools/run_loop.m with the limits of modelEquivalenceTest and builds no block.
    % Needs the project open (bus types and selectors from model_data.sldd).

    properties (TestParameter)
        % No other test uses these values, so a block that keeps p as a constant would add a build file.
        change = struct( ...
            "mass", struct("mass_factor", 1.137), ...
            "inertia", struct("inertia_factor", 1.213), ...
            "motor_lag", struct("motor_params", "motor_params_lag_35ms", "mass_factor", 1.011), ...
            "command_delay", struct("command_delay_s", 0.00325), ...
            "motor_tilt", struct("motor_tilt_deg", [2.1 1.3 2.1 1.3], "motor_tilt_error_deg", 0.3), ...
            "level", struct("levels", struct("propeller", propulsion.PropellerModel.gzFull, ...
            "body_aero", aero.BodyAeroModel.quadraticDrag), "mass_factor", 1.017))
    end

    properties
        File
        BuildFiles
    end

    methods (TestClassSetup)
        function setUp(testCase)
            root = string(fileparts(fileparts(mfilename("fullpath"))));
            testCase.File = fullfile(root, "models", modelEquivalenceTest.Model + ".slx");
            for folder = ["src", "tools", "tests", "config", "config/vehicle", "config/alloc", "config/ctrl", ...
                    "config/estimator", "config/profiles", "config/env", "config/power", "config/scenario"]
                testCase.applyFixture(matlab.unittest.fixtures.PathFixture(fullfile(root, folder)));
            end
            cache = sharedFlight.cache();
            previous = Simulink.fileGenControl("getConfig");
            Simulink.fileGenControl("set", "CacheFolder", cache, "CodeGenFolder", cache);
            testCase.addTeardown(@() Simulink.fileGenControl("set", "CacheFolder", previous.CacheFolder, ...
                "CodeGenFolder", previous.CodeGenFolder));
            testCase.addTeardown(@() modelEquivalenceTest.close());
            modelEquivalenceTest.close();
            testCase.BuildFiles = fullfile(cache, "slprj", "_jitprj", "*.l");
            % Both kinds of flight sequence once: their fields in k differ, so two blocks are built for each.
            run_flight(modelRebuildTest.base(), testCase.File);
            run_flight(modelRebuildTest.mission(0.2), testCase.File);
            testCase.assertNotEmpty(dir(testCase.BuildFiles), "the build files are counted where Simulink writes them");
        end
    end

    methods (Static)
        function cfg = base()
            % The first flight up to 6 s: armed, off the ground and climbing.
            [~, ~, cfg] = models.firstFlightSetup();
            cfg.duration_s = 6;
        end

        function cfg = mission(yaw_rad, count)
            % The example mission up to 6 s; yaw_rad of its first segment, count of its segments (default all).
            m = mission_step_responses();
            if nargin > 1, m.segments = m.segments(1:count); end
            m.segments(1).yaw_rad = yaw_rad;
            cfg = mission_config(m);
            cfg.duration_s = 6;
        end
    end

    methods
        function verifyNoBuild(testCase, cfg, name)
            before = string({dir(testCase.BuildFiles).name});
            [a, ev] = run_loop(cfg);
            b = run_flight(cfg, testCase.File);
            modelEquivalenceTest.verifySplit(testCase, name, a, ev, b, false, [3e-7, 3e-3]);
            other = run_loop(modelRebuildTest.base());
            testCase.verifyGreaterThan(max(abs(a.state - other.state), [], "all"), 1e-6, name + " changes the flight");
            testCase.verifyEmpty(setdiff(string({dir(testCase.BuildFiles).name}), before), name + ": no block is built");
        end
    end

    methods (Test)
        function anotherValueNeedsNoBuild(testCase, change)
            cfg = testCase.base();
            for name = string(fieldnames(change))', cfg.(name) = change.(name); end
            testCase.verifyNoBuild(cfg, strjoin(string(fieldnames(change)), ", "));
        end

        function anotherRotorPositionNeedsNoBuild(testCase)
            % A vehicle file with a longer arm hides the one of the repository: plant and allocator both take it from there.
            text = string(fileread(which("rigid_body_params")));
            moved = replace(text, "armXy = 0.174;", "armXy = 0.191;");
            testCase.assertNotEqual(moved, text);
            folder = testCase.applyFixture(matlab.unittest.fixtures.TemporaryFolderFixture).Folder;
            writelines(moved, fullfile(folder, "rigid_body_params.m"));
            base = models.loopSetup(testCase.base());
            before = string({dir(testCase.BuildFiles).name});
            testCase.applyFixture(matlab.unittest.fixtures.PathFixture(folder));
            cfg = testCase.base();
            p = models.loopSetup(cfg);
            testCase.verifyEqual([p.rotor(1).position_frd_m(1), p.alloc.CA_ROTOR0_PX, p.alloc.CA_ROTOR3_PX], [0.191 0.191 -0.191]);
            testCase.verifyNotEqual(p.M, base.M, "the allocator knows the new positions");
            [a, ev] = run_loop(cfg);
            modelEquivalenceTest.verifySplit(testCase, "rotor positions", a, ev, run_flight(cfg, testCase.File), false, [3e-7, 3e-3]);
            testCase.verifyEmpty(setdiff(string({dir(testCase.BuildFiles).name}), before), "no block is built");
        end

        function theControllerKeepsItsNominalMass(testCase)
            [p, ~, ~, k] = models.loopSetup(testCase.base());
            cfg = testCase.base();
            cfg.mass_factor = 1.137;
            [q, ~, ~, l] = models.loopSetup(cfg);
            testCase.verifyEqual(q.mass_properties.mass_kg, 1.137 * p.mass_properties.mass_kg, "RelTol", 1e-15);
            testCase.verifyEqual(rmfield(q, "mass_properties"), rmfield(p, "mass_properties"), "only the plant gets the new mass");
            testCase.verifyEqual(l, k, "gains and MPC_THR_HOVER stay");
        end

        function anotherMissionNeedsNoBuild(testCase)
            all = numel(mission_step_responses().segments);
            testCase.verifyNoBuild(testCase.mission(0.337), "another setpoint");
            testCase.verifyNoBuild(testCase.mission(0.311, all - 1), "one segment less");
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
