classdef propulsionPropellerL1CodegenTest < matlab.unittest.TestCase
    % Code generation of the rotor group at propeller L1 gzFull (issue #59): the MEX of propulsion.rotorArrayStep matches
    % MATLAB within 1e-12 in moving flight, and one hand value, so a wrong constant fails here too. p_propulsion is a
    % compile-time constant, as in the model (non-tunable). propulsionRotorCodegenTest covers L0 and a run-time p_propulsion.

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
        function gzFullGeneratesAndMatchesMatlab(testCase)
            fixture = testCase.applyFixture(matlab.unittest.fixtures.TemporaryFolderFixture);
            testCase.applyFixture(matlab.unittest.fixtures.CurrentFolderFixture(fixture.Folder));
            entries = rotor_params();
            pr = entries.p_rotor;
            pp = entries.p_propulsion;
            pp.level.propeller = propulsion.PropellerModel.gzFull;
            env = struct("air_density_kg_m3", 1.225, "air_velocity_frd_m_s", [5; 0; 0], "body_rates_frd_rad_s", zeros(3, 1), ...
                "height_agl_m", 10, "down_axis_frd", [0; 0; 1]);
            power = struct("bus_voltage_v", 14.8);
            s0 = propulsion.rotorArrayStepInit(pr, 769.4);
            codegen("-config:mex", "propulsion.rotorArrayStep", "-args", {zeros(16, 1), s0, env, power, pr, coder.Constant(pp), 0.00025}, ...
                "-o", "rotorArrayStepL1Mex");
            testCase.addTeardown(@() clear("rotorArrayStepL1Mex"));

            % hand value: 5 m/s forward at 769.4 rad/s, H = -0.31023 N, M_roll = -3.847e-3 N m
            w = rotorArrayStepL1Mex([769.4 * ones(4, 1); zeros(12, 1)], s0, env, power, pr, pp, 0.00025);
            testCase.verifyEqual(w.force_frd_n(1:2, 1:4), repmat([-0.31023285160; 0], 1, 4), "AbsTol", 1e-10);
            testCase.verifyEqual(w.moment_frd_nm(1:2, 1:4), repmat([-3.847e-3; 0], 1, 4), "AbsTol", 1e-12);

            stream = RandStream("mt19937ar", "Seed", 59);
            sM = s0; sC = s0;
            for k = 1:500
                ref = [500 + 700 * sin(0.03 * k + [0; 1.5; 3; 4.5]); zeros(12, 1)];
                env.air_velocity_frd_m_s = 10 * randn(stream, 3, 1);
                env.body_rates_frd_rad_s = 3 * randn(stream, 3, 1);
                [wM, tM, sM] = propulsion.rotorArrayStep(ref, sM, env, power, pr, pp, 0.00025);
                [wC, tC, sC] = rotorArrayStepL1Mex(ref, sC, env, power, pr, pp, 0.00025);
                testCase.verifyEqual(wC.force_frd_n(:, 1:4), wM.force_frd_n(:, 1:4), "AbsTol", 1e-12);
                testCase.verifyEqual(wC.moment_frd_nm(:, 1:4), wM.moment_frd_nm(:, 1:4), "AbsTol", 1e-12);
                testCase.verifyEqual(tC.rotor_thrust_n(1:4), tM.rotor_thrust_n(1:4), "AbsTol", 1e-12);
                testCase.verifyEqual([sC.omega_rad_s], [sM.omega_rad_s], "AbsTol", 1e-12);
            end
            testCase.verifyTrue(all(isnan([wC.force_frd_n(:, 5:12); wC.moment_frd_nm(:, 5:12)]), "all"), "padding NaN");
            testCase.verifyEqual(tC.propeller_model_valid, [true(4, 1); false(8, 1)]);
        end
    end
end
