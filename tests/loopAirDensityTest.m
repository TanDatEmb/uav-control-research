classdef loopAirDensityTest < matlab.unittest.TestCase
    % Air density in the loop and in the trim (issue #119): env.airDensity at the altitude of the NED origin above sea level
    % minus z. No present propeller level reads the density, so its use shows only at the edge of the ISA range
    % (11000 m, error env:input), and in the RotorEnvironment that trim_hover returns.
    % The model block is checked in tests/modelEquivalenceTest.m.

    methods (TestClassSetup)
        function addFolders(testCase)
            root = fileparts(fileparts(mfilename("fullpath")));
            for folder = ["src", "tools", "config/vehicle", "config/alloc", "config/ctrl", "config/estimator", ...
                    "config/profiles", "config/env", "config/power"]
                testCase.applyFixture(matlab.unittest.fixtures.PathFixture(fullfile(root, folder)));
            end
        end
    end

    methods (Test)
        function defaultIsTheSeaLevelConstant(testCase)
            p = models.loopSetup(loopAirDensityTest.cfg(0));
            testCase.verifyEqual(p.environment, environment_params().environment_params);
            testCase.verifyEqual(p.environment.origin_altitude_amsl_m, 0);
            testCase.verifyEqual(env.airDensity(10, p.environment), 1.225, "AbsTol", 0);
        end

        function loopReadsTheAltitudeOfEveryStep(testCase)
            % Start 5 mm below 11000 m. Climbing at 5 m/s leaves the ISA range after 1 ms, sinking stays inside.
            testCase.useAltitudeLevel(10989.995);
            testCase.verifyError(@() run_loop(loopAirDensityTest.cfg(-5)), "env:input");
            testCase.verifyWarningFree(@() run_loop(loopAirDensityTest.cfg(5)));
        end

        function initialWrenchReadsTheAltitudeOfTheStart(testCase)
            testCase.useAltitudeLevel(10990.5);
            testCase.verifyError(@() models.loopSetup(loopAirDensityTest.cfg(0)), "env:input");
        end

        function densityLevelDoesNotChangeThePresentFlight(testCase)
            reference = run_loop(loopAirDensityTest.cfg(5));
            testCase.useAltitudeLevel(488);
            testCase.verifyEqual(run_loop(loopAirDensityTest.cfg(5)), reference);
        end

        function trimEnvironmentFollowsTheAltitude(testCase)
            trim = trim_hover(struct());
            testCase.verifyEqual(trim.environment(trim.x).air_density_kg_m3, 1.225, "AbsTol", 0);
            testCase.useAltitudeLevel(990);
            high = trim_hover(struct());   % the trim is 10 m above the origin: 1000 m
            testCase.verifyEqual(high.environment(high.x).air_density_kg_m3, 1.11164, "RelTol", 5e-6);
            testCase.verifyEqual(high.rotor_speed_rad_s, trim.rotor_speed_rad_s, "AbsTol", 0);
        end
    end

    methods
        function useAltitudeLevel(testCase, originAltitude)
            % A config at level isaAltitude, for the rest of this test. trim_hover puts config/env in front of the path
            % itself, so the copy shadows it from the current folder.
            folder = testCase.applyFixture(matlab.unittest.fixtures.TemporaryFolderFixture).Folder;
            source = replace(fileread(which("environment_params")), "AtmosphereModel.isaSeaLevel", "AtmosphereModel.isaAltitude");
            changed = replace(source, """origin_altitude_amsl_m"", 0", ...
                sprintf("""origin_altitude_amsl_m"", %.17g", originAltitude));
            testCase.assertNotEqual(changed, source);
            writelines(changed, fullfile(folder, "environment_params.m"));
            testCase.applyFixture(matlab.unittest.fixtures.CurrentFolderFixture(folder));
            clear environment_params
            testCase.addTeardown(@() clear("environment_params"));
            testCase.assertEqual(environment_params().environment_params.origin_altitude_amsl_m, originAltitude);
        end
    end

    methods (Static)
        function cfg = cfg(verticalVelocity)
            % 20 ms in the air, 10 m above the origin, level; vertical velocity m/s NED (down positive).
            cfg = struct("duration_s", 0.02, "profile", "x500_corrected", ...
                "initial_state", [0; 0; -10; 0; 0; verticalVelocity; 1; zeros(6, 1)], ...
                "rates_sp_rad_s", zeros(3, 1), "thrust_sp", [0; 0; -0.5963]);
        end
    end
end
