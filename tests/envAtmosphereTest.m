classdef envAtmosphereTest < matlab.unittest.TestCase
    % Atmosphere levels (issue #119): env.airDensity, env.AtmosphereModel and config/env/environment_params.m.
    % Reference: ISO 2533:1975 (ISA, identical to US Standard Atmosphere 1976 below 11 km), density against geopotential
    % altitude, table 5 to 6 digits (tolerance = its rounding). Offset cases: Simpson integration of the hydrostatic equation, done outside MATLAB.

    methods (TestClassSetup)
        function addFolders(testCase)
            root = fileparts(fileparts(mfilename("fullpath")));
            for folder = ["src", "config/env"]
                testCase.applyFixture(matlab.unittest.fixtures.PathFixture(fullfile(root, folder)));
            end
        end
    end

    methods (Test)
        function defaultLevelReturnsTheConstantAtAnyAltitude(testCase)
            % L0 unchanged: exactly the constant that the loop uses today; neither altitude nor offset is read.
            p = environment_params().environment_params;
            testCase.verifyEqual(p.level.atmosphere, env.AtmosphereModel.isaSeaLevel);
            testCase.verifyEqual(p.air_density_kg_m3, 1.225);
            p.temperature_offset_k = 20;
            for altitude = [-1000, 0, 488, 11000, 50000, NaN]
                testCase.verifyEqual(env.airDensity(altitude, p), 1.225, "AbsTol", 0);
            end
        end

        function eachLevelReadsOnlyItsOwnParameter(testCase)
            p = environment_params().environment_params;
            p.air_density_kg_m3 = 1.1;
            testCase.verifyEqual(env.airDensity(0, p), 1.1, "AbsTol", 0);
            p.level.atmosphere = env.AtmosphereModel.isaAltitude;
            testCase.verifyEqual(env.airDensity(1000, p), 1.11164, "RelTol", 5e-6);
        end

        function configKeepsTheExistingFields(testCase)
            p = environment_params().environment_params;
            testCase.verifyEqual(p.wind_ned_m_s, zeros(3, 1));
            testCase.verifyEqual(p.temperature_offset_k, 0);
        end

        function densityMatchesTheIsaTable(testCase)
            p = envAtmosphereTest.altitudeLevel(0);
            table = [-2000 1.47808; -1000 1.34700; 0 1.22500; 1000 1.11164; 2000 1.00649; 3000 0.909122; 5000 0.736116; ...
                10000 0.412706; 11000 0.363918];
            for row = table'
                testCase.verifyEqual(env.airDensity(row(1), p), row(2), "RelTol", 5e-6, sprintf("%g m", row(1)));
            end
        end

        function seaLevelAgreesWithTheConstantLevel(testCase)
            % The two levels meet at sea level: p0/(R T0) = 1.225 to the digits of R.
            testCase.verifyEqual(env.airDensity(0, envAtmosphereTest.altitudeLevel(0)), 1.225, "RelTol", 1e-7);
        end

        function temperatureOffsetMatchesTheHydrostaticIntegral(testCase)
            % [altitude, offset, density]
            cases = [0 20 1.1454932832143878; 1000 20 1.0461357085560035; 1000 -20 1.1858281119209848; ...
                488 15 1.1134111741619317];
            for row = cases'
                testCase.verifyEqual(env.airDensity(row(1), envAtmosphereTest.altitudeLevel(row(2))), row(3), ...
                    "RelTol", 1e-10, sprintf("%g m, %+g K", row(1), row(2)));
            end
        end

        function airDensityRejectsBadInput(testCase)
            p = envAtmosphereTest.altitudeLevel(0);
            for altitude = {NaN, Inf, [0; 1], single(0), 1i, -2000.1, 11000.1}
                testCase.verifyError(@() env.airDensity(altitude{1}, p), "env:input");
            end
            for offset = {NaN, Inf, [0 0], single(1), 1i, -60.1, 60.1}
                p.temperature_offset_k = offset{1};
                testCase.verifyError(@() env.airDensity(0, p), "env:params");
            end
            p = envAtmosphereTest.altitudeLevel(0);
            for level = {1, repmat(env.AtmosphereModel.isaAltitude, 1, 2)}   % a number or a vector is not a level
                p.level.atmosphere = level{1};
                testCase.verifyError(@() env.airDensity(0, p), "env:params");
            end
            p = environment_params().environment_params;
            for density = {0, -1, NaN, Inf, [1 1], single(1), 1i}
                p.air_density_kg_m3 = density{1};
                testCase.verifyError(@() env.airDensity(0, p), "env:params");
            end
        end

        function rangeLimitsAreAccepted(testCase)
            p = envAtmosphereTest.altitudeLevel(0);
            testCase.verifyGreaterThan(env.airDensity(-2000, p), env.airDensity(11000, p));
            for offset = [-60, 60]
                testCase.verifyGreaterThan(env.airDensity(11000, envAtmosphereTest.altitudeLevel(offset)), 0);
            end
        end
    end

    methods (Static)
        function p = altitudeLevel(offset)
            p = environment_params().environment_params;
            p.level.atmosphere = env.AtmosphereModel.isaAltitude;
            p.temperature_offset_k = offset;
        end
    end
end
