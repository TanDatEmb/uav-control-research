classdef loopAirDensityTest < matlab.unittest.TestCase
    % Air density in the loop and in the trim (issue #119): plant.airDensity at the altitude of the NED origin above sea
    % level minus z. No present propeller level reads the density, so in run_loop its use shows only at the edge of the ISA
    % range (11000 m, error env:input). tests/modelEquivalenceTest.m checks the value that reaches the rotors in the model,
    % which is built from the same table. The density of the initial wrench gets its value test with the first level that
    % reads it (#60).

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
        function altitudeIsTheOriginMinusZ(testCase)
            % ISA table: 1.11164 kg/m^3 at 1000 m, 1.00649 at 2000 m.
            high = loopAirDensityTest.altitudeLevel(1500);
            testCase.verifyEqual(plant.airDensity([0; 0; 500; zeros(10, 1)], high), 1.11164, "RelTol", 5e-6);
            testCase.verifyEqual(plant.airDensity([0; 0; -500; zeros(10, 1)], high), 1.00649, "RelTol", 5e-6);
        end

        function defaultIsTheSeaLevelConstant(testCase)
            p = models.loopSetup(loopAirDensityTest.cfg(0));
            testCase.verifyEqual(p.environment, environment_params().environment_params);
            testCase.verifyEqual(p.environment.origin_altitude_amsl_m, 0);
            testCase.verifyEqual(plant.airDensity([0; 0; -10; zeros(10, 1)], p.environment), 1.225, "AbsTol", 0);
        end

        function loopReadsTheAltitudeOfEveryStep(testCase)
            % Start 5 mm below 11000 m. Climbing at 5 m/s leaves the ISA range after 1 ms, sinking stays inside.
            edge = loopAirDensityTest.altitudeLevel(10989.995);
            testCase.verifyError(@() run_loop(loopAirDensityTest.cfg(-5, edge)), "env:input");
            testCase.verifyWarningFree(@() run_loop(loopAirDensityTest.cfg(5, edge)));
        end

        function initialWrenchReadsTheAltitudeOfTheStart(testCase)
            outside = loopAirDensityTest.cfg(0, loopAirDensityTest.altitudeLevel(10990.5));
            testCase.verifyError(@() models.loopSetup(outside), "env:input");
        end

        function densityLevelDoesNotChangeThePresentFlight(testCase)
            testCase.verifyEqual(run_loop(loopAirDensityTest.cfg(5, loopAirDensityTest.altitudeLevel(488))), ...
                run_loop(loopAirDensityTest.cfg(5)));
        end

        function badEnvironmentIsRejected(testCase)
            good = environment_params().environment_params;
            bad = {1, rmfield(good, "origin_altitude_amsl_m"), setfield(good, "extra", 1), [good, good], ...
                setfield(good, "level", 1), setfield(good, "level", struct("atmosphere", 1, "wind", env.WindModel.steady)), ...
                setfield(good, "level", struct("atmosphere", good.level.atmosphere)), ...
                setfield(good, "level", struct("atmosphere", good.level.atmosphere, "wind", 1)), ...
                setfield(good, "wind_ned_m_s", [0; NaN; 0]), setfield(good, "origin_altitude_amsl_m", NaN), ...
                setfield(good, "origin_altitude_amsl_m", single(0)), setfield(good, "temperature_offset_k", [0 0]), ...
                setfield(good, "air_density_kg_m3", Inf)}; %#ok<SFLD>
            for k = 1:numel(bad)
                testCase.verifyError(@() models.loopSetup(loopAirDensityTest.cfg(0, bad{k})), "loop:config", sprintf("%d", k));
                testCase.verifyError(@() trim_hover(struct("environment", bad{k})), "trim:config", sprintf("%d", k));
            end
        end

        function fieldOrderDoesNotMatter(testCase)
            nominal = environment_params().environment_params;
            p = models.loopSetup(loopAirDensityTest.cfg(0, orderfields(nominal, flip(fieldnames(nominal)))));
            testCase.verifyEqual(fieldnames(p.environment), fieldnames(nominal));
        end

        function trimEnvironmentFollowsTheAltitude(testCase)
            % The trim is 10 m above the origin: 1000 m. 20 K above ISA: value of tests/envAtmosphereTest.m.
            trim = trim_hover(struct());
            testCase.verifyEqual(trim.environment(trim.x).air_density_kg_m3, 1.225, "AbsTol", 0);
            hot = loopAirDensityTest.altitudeLevel(990);
            hot.temperature_offset_k = 20;
            high = trim_hover(struct("environment", hot));
            testCase.verifyEqual(high.environment(high.x).air_density_kg_m3, 1.0461357085560035, "RelTol", 1e-9);
            testCase.verifyEqual(high.rotor_speed_rad_s, trim.rotor_speed_rad_s, "AbsTol", 0);
        end
    end

    methods (Static)
        function p = altitudeLevel(originAltitude)
            p = environment_params().environment_params;
            p.level.atmosphere = env.AtmosphereModel.isaAltitude;
            p.origin_altitude_amsl_m = originAltitude;
        end

        function cfg = cfg(verticalVelocity, environment)
            % 20 ms in the air, 10 m above the origin, level; vertical velocity m/s NED (down positive).
            cfg = struct("duration_s", 0.02, "profile", "x500_corrected", ...
                "initial_state", [0; 0; -10; 0; 0; verticalVelocity; 1; zeros(6, 1)], ...
                "rates_sp_rad_s", zeros(3, 1), "thrust_sp", [0; 0; -0.5963]);
            if nargin > 1, cfg.environment = environment; end
        end
    end
end
