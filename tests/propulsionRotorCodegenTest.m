classdef propulsionRotorCodegenTest < matlab.unittest.TestCase
    % Code generation of the rotor group at L0 (issue #85, criterion 7): the model's rotor block calls
    % propulsion.rotorArrayStep (ADR-0005 D33, fallback A), the plant calls plant.wrenchSum and plant.rotorEnvironment.
    % Each MEX must match MATLAB within 1e-12; the MEX is also checked against a hand value, so a wrong constant fails
    % here and not only in the MATLAB tests. verifyEqual fails on NaN where NaN is not expected; the padding is
    % checked with isnan. Error branches are tested in MATLAB only (propulsionRotorTest).

    methods (TestClassSetup)
        function addFolders(testCase)
            root = fileparts(fileparts(mfilename("fullpath")));
            for folder = ["src", "config/vehicle"]
                testCase.applyFixture(matlab.unittest.fixtures.PathFixture(fullfile(root, folder)));
            end
            testCase.assumeTrue(license("test", "MATLAB_Coder") == 1 && ~isempty(which("codegen")), "MATLAB Coder needed");
        end
    end

    methods (TestMethodSetup)
        function useTemporaryFolder(testCase)
            fixture = testCase.applyFixture(matlab.unittest.fixtures.TemporaryFolderFixture);
            testCase.applyFixture(matlab.unittest.fixtures.CurrentFolderFixture(fixture.Folder));
        end
    end

    methods (Test)
        function motorAndEscLevelOneMatchMatlab(testCase)
            % Governor and dcMotor (#86): full speed steps with the current limits, coasting and a tick of every branch.
            [pr, pp] = propulsionRotorCodegenTest.params();
            pp.level.motor = propulsion.MotorModel.dcMotor;
            pp.level.esc = propulsion.EscModel.governor;
            env = propulsionRotorCodegenTest.env();
            power = struct("bus_voltage_v", 14.8);
            sM = propulsion.rotorArrayStepInit(pr, [150; 1000; 500; 0]);
            sC = sM;
            codegen("-config:mex", "propulsion.rotorArrayStep", "-args", {zeros(16, 1), sM, env, power, pr, pp, 0.00025}, ...
                "-o", "rotorArrayStepL1Mex");
            testCase.addTeardown(@() clear("rotorArrayStepL1Mex"));
            commands = [1000 150 0 700; 150 1000 700 0; 700 700 700 700]';
            current = zeros(4, 1200);
            for k = 1:1200
                ref = [commands(:, ceil(k / 400)); zeros(12, 1)];
                [wM, tM, sM] = propulsion.rotorArrayStep(ref, sM, env, power, pr, pp, 0.00025);
                [wC, tC, sC] = rotorArrayStepL1Mex(ref, sC, env, power, pr, pp, 0.00025);
                testCase.verifyEqual(wC.force_frd_n(:, 1:4), wM.force_frd_n(:, 1:4), "AbsTol", 1e-10);
                testCase.verifyEqual(tC.rotor_speed_rad_s(1:4), tM.rotor_speed_rad_s(1:4), "AbsTol", 1e-9);
                testCase.verifyEqual(tC.esc_duty(1:4), tM.esc_duty(1:4), "AbsTol", 1e-10);
                testCase.verifyEqual(tC.motor_current_a(1:4), tM.motor_current_a(1:4), "AbsTol", 1e-8);
                testCase.verifyEqual(tC.battery_current_a(1:4), tM.battery_current_a(1:4), "AbsTol", 1e-8);
                testCase.verifyEqual(wC.moment_frd_nm(:, 1:4), wM.moment_frd_nm(:, 1:4), "AbsTol", 1e-10);
                testCase.verifyEqual([sC.esc_integrator], [sM.esc_integrator], "AbsTol", 1e-10);
                current(:, k) = tC.motor_current_a(1:4);
            end
            testCase.verifyEqual([max(current(1, :)), min(current(2, :))], [20, -20], "AbsTol", 1e-6, "both current limits in the mex");
            testCase.verifyEqual(current(3, 1:400), zeros(1, 400), "coasting");
        end

        function rotorMomentumMatchesMatlab(testCase)
            % hub_wrench level momentum (#87) on the same inputs, turning body and changing speeds.
            [pr, pp] = propulsionRotorCodegenTest.params();
            pp.level.rotor_body = propulsion.RotorBodyModel.momentum;
            env = propulsionRotorCodegenTest.env();
            stream = RandStream("mt19937ar", "Seed", 87);
            slots = @(x) [x; NaN(8, 1)];
            columns = @(x) [x, NaN(3, 8)];
            args = {slots(ones(4, 1)), slots(ones(4, 1)), columns(ones(3, 4)), columns(ones(3, 4)), columns(ones(3, 4)), ...
                slots(ones(4, 1)), slots(ones(4, 1)), env, pr, pp, 0.00025};
            codegen("-config:mex", "propulsion.hubWrench", "-args", args, "-o", "hubWrenchMex");
            testCase.addTeardown(@() clear("hubWrenchMex"));
            for k = 1:100
                speed = 1000 * rand(stream, 4, 1);
                env.body_rates_frd_rad_s = 3 * randn(stream, 3, 1);
                args = {slots(5 * rand(stream, 4, 1)), slots(0.1 * rand(stream, 4, 1)), columns(randn(stream, 3, 4)), ...
                    columns(0.01 * randn(stream, 3, 4)), columns(0.1 * randn(stream, 3, 4)), ...
                    slots(speed), slots(speed + randn(stream, 4, 1)), env, pr, pp, 0.00025};
                expected = propulsion.hubWrench(args{:});
                actual = hubWrenchMex(args{:});
                testCase.verifyEqual(actual.force_frd_n(:, 1:4), expected.force_frd_n(:, 1:4), "AbsTol", 1e-12);
                testCase.verifyEqual(actual.moment_frd_nm(:, 1:4), expected.moment_frd_nm(:, 1:4), "AbsTol", 1e-12);
            end
            testCase.verifyTrue(all(isnan(actual.moment_frd_nm(:, 5:12)), "all"));
        end

        function rotorArrayStepGeneratesAndMatchesMatlab(testCase)
            [pr, pp] = propulsionRotorCodegenTest.params();
            pr(3).thrust_scale = 0.8;   % per-rotor knobs reach the generated code
            pr(2).time_constant_scale = 1.5;
            env = propulsionRotorCodegenTest.env();
            power = struct("bus_voltage_v", 14.8);
            s0 = propulsion.rotorArrayStepInit(pr, [150; 1000; 500; 769.43]);
            ref0 = [s0(1:4).omega_rad_s, zeros(1, 12)]';
            codegen("-config:mex", "propulsion.rotorArrayStep", "-args", {ref0, s0, env, power, pr, pp, 0.00025}, ...
                "-o", "rotorArrayStepMex");
            codegen("-config:mex", "propulsion.rotorArrayStepInit", "-args", {pr, ones(4, 1)}, "-o", "rotorArrayStepInitMex");
            testCase.addTeardown(@() clear("rotorArrayStepMex", "rotorArrayStepInitMex"));

            testCase.verifyEqual(rotorArrayStepInitMex(pr, [150; 1000; 500; 769.43]), s0, "AbsTol", 0);
            sM = s0; sC = s0; hitMax = false(4, 1); hitMin = false(4, 1);
            for k = 1:1400   % slow swings (157 ms period): both clamps
                ref = [500 + 1500 * sin(0.01 * k + [0; 1.5; 3; 4.5]); zeros(12, 1)];
                [wM, tM, sM] = propulsion.rotorArrayStep(ref, sM, env, power, pr, pp, 0.00025);
                [wC, tC, sC] = rotorArrayStepMex(ref, sC, env, power, pr, pp, 0.00025);
                testCase.verifyEqual(wC.force_frd_n(:, 1:4), wM.force_frd_n(:, 1:4), "AbsTol", 1e-12);
                testCase.verifyEqual(wC.moment_frd_nm(:, 1:4), wM.moment_frd_nm(:, 1:4), "AbsTol", 1e-12);
                testCase.verifyEqual(tC.rotor_speed_rad_s(1:4), tM.rotor_speed_rad_s(1:4), "AbsTol", 1e-12);
                testCase.verifyEqual(tC.rotor_thrust_n(1:4), tM.rotor_thrust_n(1:4), "AbsTol", 1e-12);
                testCase.verifyEqual([sC.omega_rad_s], [sM.omega_rad_s], "AbsTol", 1e-12);
                hitMax = hitMax | tC.rotor_speed_rad_s(1:4) == pp.SIM_GZ_EC_MAX;
                hitMin = hitMin | tC.rotor_speed_rad_s(1:4) == 0;
            end
            testCase.verifyTrue(all(hitMax) && all(hitMin), "every rotor reached both clamps in the mex");
            testCase.verifyTrue(all(isnan(wC.force_frd_n(:, 5:12)), "all") && all(isnan(tC.esc_duty(5:12))), "padding NaN");
            testCase.verifyEqual(tC.propeller_model_valid, [true(4, 1); false(8, 1)]);
            testCase.verifyEqual(tC.winding_temperature_degc(1:4), 25 * ones(4, 1));

            % hand value: rotor 3 at 1000 rad/s with thrust_scale 0.8 gives 0.8 k_F 1000^2 = 6.838864 N
            s1 = propulsion.rotorArrayStepInit(pr, 1000);
            [w1, t1] = rotorArrayStepMex(1000 * ones(16, 1), s1, env, power, pr, pp, 0.00025);
            testCase.verifyEqual(t1.rotor_thrust_n(3), 0.8 * 8.54858e-6 * 1e6, "AbsTol", 1e-12);
            testCase.verifyEqual(w1.moment_frd_nm(3, 1:4), 0.016 * 8.54858e-6 * 1e6 * [1 1 -1 -1], "AbsTol", 1e-12);
        end

        function wrenchSumGeneratesAndMatchesMatlab(testCase)
            [pr, ~] = propulsionRotorCodegenTest.params();
            stream = RandStream("mt19937ar", "Seed", 7);
            w = struct("force_frd_n", NaN(3, 12), "moment_frd_nm", NaN(3, 12));
            aero = struct("force_frd_n", zeros(3, 1), "torque_frd_nm", zeros(3, 1));
            codegen("-config:mex", "plant.wrenchSum", "-args", {w, pr, aero, aero}, "-o", "wrenchSumMex");
            testCase.addTeardown(@() clear("wrenchSumMex"));
            for k = 1:50
                w.force_frd_n(:, 1:4) = 10 * randn(stream, 3, 4);
                w.moment_frd_nm(:, 1:4) = randn(stream, 3, 4);
                ext = struct("force_frd_n", randn(stream, 3, 1), "torque_frd_nm", randn(stream, 3, 1));
                [fM, mM] = plant.wrenchSum(w, pr, aero, ext);
                [fC, mC] = wrenchSumMex(w, pr, aero, ext);
                testCase.verifyEqual(fC, fM, "AbsTol", 1e-12);
                testCase.verifyEqual(mC, mM, "AbsTol", 1e-12);
            end
            % hand value: only rotor 1, F = (0, 0, -10) at (0.174, 0.174, -0.06): moment (-1.74, 1.74, 0)
            w.force_frd_n(:, 1:4) = [[0; 0; -10], zeros(3, 3)];
            w.moment_frd_nm(:, 1:4) = 0;
            [f, m] = wrenchSumMex(w, pr, aero, aero);
            testCase.verifyEqual(f, [0; 0; -10], "AbsTol", 1e-12);
            testCase.verifyEqual(m, [-1.74; 1.74; 0], "AbsTol", 1e-12);
        end

        function rotorEnvironmentGeneratesAndMatchesMatlab(testCase)
            x0 = [0; 0; -1; zeros(3, 1); 1; 0; 0; 0; zeros(3, 1)];
            codegen("-config:mex", "plant.rotorEnvironment", "-args", {x0, zeros(3, 1), 1.225, 0}, "-o", "rotorEnvironmentMex");
            testCase.addTeardown(@() clear("rotorEnvironmentMex"));
            stream = RandStream("mt19937ar", "Seed", 6);
            for k = 1:50
                q = randn(stream, 4, 1);
                x = [randn(stream, 6, 1); q / norm(q); randn(stream, 3, 1)];
                wind = randn(stream, 3, 1);
                eM = plant.rotorEnvironment(x, wind, 1.1, 0.3);
                eC = rotorEnvironmentMex(x, wind, 1.1, 0.3);
                for f = string(fieldnames(eM))'
                    testCase.verifyEqual(eC.(f), eM.(f), "AbsTol", 1e-12, f);
                end
            end
            % hand value: yaw 90 deg, NED velocity (1, 2, -3), zero wind: FRD (2, -1, -3); height 0.5 + 10
            e = rotorEnvironmentMex([3; 4; -10; 1; 2; -3; cos(pi / 4); 0; 0; sin(pi / 4); 0; 0; 0], zeros(3, 1), 1.225, 0.5);
            testCase.verifyEqual(e.air_velocity_frd_m_s, [2; -1; -3], "AbsTol", 1e-12);
            testCase.verifyEqual(e.height_agl_m, 10.5, "AbsTol", 1e-12);
        end
    end

    methods (Static, Access = private)
        function [pr, pp] = params()
            entries = rotor_params();
            pr = entries.p_rotor;
            pp = entries.p_propulsion;
        end

        function e = env()
            e = plant.rotorEnvironment([0; 0; -1; zeros(3, 1); 1; 0; 0; 0; zeros(3, 1)], zeros(3, 1), 1.225, 0);
        end
    end
end
