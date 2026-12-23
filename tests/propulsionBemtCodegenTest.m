classdef propulsionBemtCodegenTest < matlab.unittest.TestCase
    % Code generation of the bemt functions (issue #60): the MEX files match MATLAB within 1e-12, plus one hover value.
    % The blade data are a compile-time constant, as the propeller parameters in the model (ADR-0005 D31).

    properties (TestParameter)
        physical = {'bemt', 'advanceRatioTable'}
    end

    methods (TestClassSetup)
        function addFolders(testCase)
            root = fileparts(fileparts(mfilename("fullpath")));
            for folder = ["src", "config/vehicle"]
                testCase.applyFixture(matlab.unittest.fixtures.PathFixture(fullfile(root, folder)));
            end
            testCase.assumeTrue(license("test", "MATLAB_Coder") == 1 && ~isempty(which("codegen")), "MATLAB Coder needed");
        end
    end

    methods (Test)
        function functionsGenerateAndMatchMatlab(testCase)
            fixture = testCase.applyFixture(matlab.unittest.fixtures.TemporaryFolderFixture);
            testCase.applyFixture(matlab.unittest.fixtures.CurrentFolderFixture(fixture.Folder));
            b = propulsion.bemtCalibration(8.54858e-6, 0.016 * 8.54858e-6, 1.225, 0.1397, 0.0911, 5.7, 1.15);
            codegen("-config:mex", "propulsion.bemtThrustTorque", "-args", {0, 0, 0, 1.225, coder.Constant(b)}, "-o", "bemtMex");
            codegen("-config:mex", "propulsion.rollingMoment", "-args", {0, zeros(3, 1), 1, 1e-6}, "-o", "rollMex");
            testCase.addTeardown(@() clear("bemtMex", "rollMex"));

            testCase.verifyEqual(bemtMex(1000, 0, 0, 1.225, b), 8.54858, "AbsTol", 1e-10);
            testCase.verifyEqual(rollMex(1000, [5; 0; 0], -1, 1e-6), [5e-3; 0; 0], "AbsTol", 1e-15);
            stream = RandStream("mt19937ar", "Seed", 60);
            for k = 1:500
                omega = 1000 * rand(stream) * (mod(k, 10) > 0) + 0.5 * (mod(k, 10) == 0);
                climb = 20 * (rand(stream) - 0.5);
                inPlane = 10 * rand(stream);
                [T, Q, valid] = propulsion.bemtThrustTorque(omega, climb, inPlane, 1.1, b);
                [TC, QC, validC] = bemtMex(omega, climb, inPlane, 1.1, b);
                testCase.verifyEqual([TC, QC], [T, Q], "AbsTol", 1e-12);
                testCase.verifyEqual(validC, valid);
            end
        end

        function rotorGroupGeneratesAndMatchesMatlab(testCase, physical)
            fixture = testCase.applyFixture(matlab.unittest.fixtures.TemporaryFolderFixture);
            testCase.applyFixture(matlab.unittest.fixtures.CurrentFolderFixture(fixture.Folder));
            entries = rotor_params();
            pr = entries.p_rotor;
            pp = entries.p_propulsion;
            pp.level.propeller = propulsion.PropellerModel.(physical);
            pp.ground_effect = true;   % issue #154
            pp.vortex_ring = true;
            pp.imbalance = true;       % issue #153
            sM = propulsion.rotorArrayStepInit(pr, 700);
            sC = sM;
            air = struct("air_density_kg_m3", 1.1, "air_velocity_frd_m_s", [5; 0; 0], "body_rates_frd_rad_s", zeros(3, 1), ...
                "height_agl_m", 5, "down_axis_frd", [0; 0; 1]);
            power = struct("bus_voltage_v", 14.8);
            codegen("-config:mex", "propulsion.rotorArrayStep", "-args", {zeros(16, 1), sM, air, power, pr, ...
                coder.Constant(pp), 0.00025}, "-o", "rotorArrayStepL2Mex");
            testCase.addTeardown(@() clear("rotorArrayStepL2Mex"));
            stream = RandStream("mt19937ar", "Seed", 61);
            for k = 1:200
                command = [1000 * rand(stream, 4, 1); zeros(12, 1)];
                if mod(k, 10) == 0   % one rotor in the hover branch below 1 rad/s
                    sM(1).omega_rad_s = 0.5;
                    sC(1).omega_rad_s = 0.5;
                    command(1) = 0.5;
                end
                air.air_density_kg_m3 = 0.8 + 0.4 * rand(stream);
                air.height_agl_m = 1.5 * rand(stream);
                air.air_velocity_frd_m_s = 5 * randn(stream, 3, 1);
                air.body_rates_frd_rad_s = 2 * randn(stream, 3, 1);
                [wM, tM, sM] = propulsion.rotorArrayStep(command, sM, air, power, pr, pp, 0.00025);
                [wC, tC, sC] = rotorArrayStepL2Mex(command, sC, air, power, pr, pp, 0.00025);
                testCase.verifyEqual(wC, wM, "AbsTol", 1e-12);
                testCase.verifyEqual(tC, tM, "AbsTol", 1e-12);
            end
        end
    end
end
