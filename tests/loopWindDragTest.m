classdef loopWindDragTest < matlab.unittest.TestCase
    % Wind and body drag in tools/run_loop.m and tools/trim_hover.m (issue #63, docs/PLANT_ARCHITECTURE.md 11.4). The
    % functions: tests/envWindTest.m and tests/aeroBodyDragTest.m; the model: tests/modelVariantTest.m.

    methods (TestClassSetup)
        function addFolders(testCase)
            root = fileparts(fileparts(mfilename("fullpath")));
            for folder = ["src", "tools", "config/vehicle", "config/alloc", "config/ctrl", "config/estimator", ...
                    "config/profiles", "config/env", "config/power"]
                testCase.applyFixture(matlab.unittest.fixtures.PathFixture(fullfile(root, folder)));
            end
        end
    end

    methods (Static)
        function cfg = cfg(level, wind)
            % In the air, level, 10 m above the origin.
            cfg = struct("duration_s", 0.1, "profile", "x500_corrected", ...
                "initial_state", [0; 0; -10; zeros(3, 1); 1; zeros(6, 1)], ...
                "rates_sp_rad_s", zeros(3, 1), "thrust_sp", [0; 0; -0.5963]);
            cfg.environment = environment_params().environment_params;
            cfg.environment.level.wind = level;
            cfg.environment.wind_ned_m_s = wind;
        end
    end

    methods
        function useWindLevels(testCase)
            % A copy of config/vehicle with Propeller gzFull and body drag: at L0 no force depends on the wind.
            copy = string(testCase.applyFixture(matlab.unittest.fixtures.TemporaryFolderFixture).Folder);
            root = fileparts(fileparts(mfilename("fullpath")));
            copyfile(fullfile(root, "config", "vehicle"), copy);
            for change = ["rotor_params.m", "propulsion.PropellerModel.gzHover", "propulsion.PropellerModel.gzFull"; ...
                    "body_aero_params.m", "aero.BodyAeroModel.none", "aero.BodyAeroModel.quadraticDrag"]'
                file = fullfile(copy, change(1));
                text = string(fileread(file));
                testCase.assertEqual(count(text, change(2)), 1, change(1));
                writelines(replace(text, change(2), change(3)), file);
            end
            testCase.applyFixture(matlab.unittest.fixtures.PathFixture(copy));
            testCase.addTeardown(@() clear("rotor_params", "body_aero_params"));
        end
    end

    methods (Test)
        function drydenNeedsASeed(testCase)
            cfg = loopWindDragTest.cfg(env.WindModel.dryden, [5; 0; 0]);
            testCase.verifyError(@() models.loopSetup(cfg), "loop:config");
            for bad = {-1, 0.5, "1", [1 2], 2^32}
                cfg.seed = bad{1};
                testCase.verifyError(@() models.loopSetup(cfg), "loop:config");
            end
        end

        function noiseTableKeepsItsSize(testCase)
            % Six minutes, then whole minutes, at every level: another duration or level needs no build.
            cfg = loopWindDragTest.cfg(env.WindModel.steady, zeros(3, 1));
            [~, ~, ~, k] = models.loopSetup(cfg);
            testCase.verifyEqual(k.wind_white_noise, zeros(3, 180001));
            cfg.environment.level.wind = env.WindModel.dryden;
            cfg.seed = 7;
            cfg.duration_s = 60;
            [~, ~, ~, k] = models.loopSetup(cfg);
            testCase.verifyEqual(k.wind_white_noise, env.windWhiteNoise(7, 180001));
            cfg.duration_s = 360;
            [~, ~, ~, k] = models.loopSetup(cfg);
            testCase.verifySize(k.wind_white_noise, [3 180001]);
            cfg.duration_s = 360.02;
            [~, ~, ~, k] = models.loopSetup(cfg);
            testCase.verifySize(k.wind_white_noise, [3 210001]);
        end

        function seedOfTheFlightSequenceIsTheDefault(testCase)
            % The scenario holds the seed; cfg.seed replaces it. A cfg that went through loopSetup takes a new scenario seed.
            [~, ~, cfg] = models.firstFlightSetup();
            cfg.flight_sequence.seed = 5;
            [~, ~, ~, k] = models.loopSetup(cfg);
            testCase.verifyEqual(k.wind_white_noise(:, 1:4), env.windWhiteNoise(5, 4));
            cfg.seed = 6;
            [~, ~, ~, k] = models.loopSetup(cfg);
            testCase.verifyEqual(k.wind_white_noise(:, 1:4), env.windWhiteNoise(6, 4));
        end

        function turbulenceFollowsTheSeed(testCase)
            testCase.useWindLevels();
            cfg = loopWindDragTest.cfg(env.WindModel.dryden, [5; 0; 0]);
            cfg.seed = 1;
            first = run_loop(cfg);
            cfg.seed = 2;
            other = run_loop(cfg);
            cfg.seed = 1;
            testCase.verifyEqual(run_loop(cfg), first, "same seed, bit for bit");
            steady = run_loop(loopWindDragTest.cfg(env.WindModel.steady, [5; 0; 0]));
            for log = [other, steady]
                testCase.verifyGreaterThan(max(abs(log.state(end, 4:6) - first.state(end, 4:6))), 1e-6);
            end
        end

        function trimWithBodyDrag(testCase)
            % At rest in still air there is no drag; a horizontal wind needs a tilt, so no level hover exists.
            drag = body_aero_params().body_aero_params;
            drag.level.body_aero = aero.BodyAeroModel.quadraticDrag;
            testCase.verifyEqual(trim_hover(struct("body_aero_params", drag)).rotor_speed_rad_s, ...
                trim_hover(struct()).rotor_speed_rad_s);
            air = environment_params().environment_params;
            air.wind_ned_m_s = [5; 0; 0];
            testCase.verifyError(@() trim_hover(struct("body_aero_params", drag, "environment", air)), "trim:noSolution");
            bad = drag;
            bad.level = repmat(drag.level, 1, 2);
            testCase.verifyError(@() trim_hover(struct("body_aero_params", bad)), "trim:config");
            for area = {[1 1 1], complex([1; 1; 1], 1), sparse([1; 1; 1])}
                drag.drag_area_m2 = area{1};
                testCase.verifyError(@() trim_hover(struct("body_aero_params", drag)), "trim:config");
            end
        end

        function drydenWithoutMeanWindEqualsSteady(testCase)
            testCase.useWindLevels();
            steady = run_loop(loopWindDragTest.cfg(env.WindModel.steady, zeros(3, 1)));
            cfg = loopWindDragTest.cfg(env.WindModel.dryden, zeros(3, 1));
            cfg.seed = 1;
            testCase.verifyEqual(run_loop(cfg), steady);
        end

        function hoverTiltsIntoTheWind(testCase)
            % Position hold in 5 m/s steady wind from the north, Propeller gzFull and body drag: 4.4 deg (11.2), within 5 %.
            % At rest the horizontal force balance is m g tan(tilt) = rotor drag + body drag.
            testCase.useWindLevels();
            cfg = loopWindDragTest.cfg(env.WindModel.steady, [-5; 0; 0]);
            cfg.duration_s = 15;
            cfg.attitude_control = true;
            cfg.position_control = true;
            cfg.position_sp = [0; 0; -10];
            log = run_loop(cfg);
            last = log.state(log.time_s >= 14, :);
            testCase.assertLessThan(max(abs(last(:, 4:6)), [], "all"), 0.02, "settled");
            thrust = zeros(3, height(last));   % direction, NED
            for k = 1:height(last), thrust(:, k) = frames.rotateBodyToWorld(last(k, 7:10)', [0; 0; -1]); end
            testCase.verifyEqual(mean(frames.radToDeg(acos(-thrust(3, :)))), 4.4, "RelTol", 0.05);
            testCase.verifyGreaterThan(mean(thrust(1, :)), 0, "thrust to the north, into the wind");
        end
    end
end
