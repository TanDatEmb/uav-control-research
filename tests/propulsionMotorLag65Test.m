classdef propulsionMotorLag65Test < matlab.unittest.TestCase
    % Motor file config/vehicle/motor_params_lag_65ms.m and the setup with it (issue #357).

    methods (TestClassSetup)
        function addFolders(testCase)
            root = fileparts(fileparts(mfilename("fullpath")));
            for folder = ["src", "tools", "config/vehicle", "config/alloc", "config/ctrl", "config/estimator", "config/profiles", ...
                    "config/env", "config/power", "config/scenario"]
                testCase.applyFixture(matlab.unittest.fixtures.PathFixture(fullfile(root, folder)));
            end
        end
    end

    methods (Test)
        function onlyTheLagDiffersFrom35ms(testCase)
            slow = motor_params_lag_65ms().motor_params_lag_65ms;
            fast = motor_params_lag_35ms().motor_params_lag_35ms;
            testCase.verifyEqual(slow.time_constant_up_s, 0.065);
            testCase.verifyEqual(slow.time_constant_down_s, 0.065);
            for name = setdiff(string(fieldnames(fast))', ["time_constant_up_s", "time_constant_down_s"])
                testCase.verifyEqual(slow.(name), fast.(name), name);
            end
        end

        function rotorParamsAndLoopSetupTakeIt(testCase)
            rotor = rotor_params("motor_params_lag_65ms");
            testCase.verifyNotEqual(rotor.p_propulsion, rotor_params("motor_params_lag_35ms").p_propulsion, "the lag is in it");
            cfg = struct("duration_s", 0.01, "initial_state", [0; 0; -10; 0; 0; 0; 1; 0; 0; 0; 0; 0; 0], "thrust_sp", [0; 0; -0.5963], ...
                "motor_params", "motor_params_lag_65ms");
            p = models.loopSetup(cfg);
            testCase.verifyEqual(p.propulsion, rotor.p_propulsion);
            cfg.motor_params = "motor_params_lag_99ms";
            testCase.verifyError(@() models.loopSetup(cfg), "loop:config");
            testCase.verifyError(@() rotor_params("motor_params_lag_99ms"), "rotor_params:motor");
        end

        function setupOf65msIsTheOneOf35msWithItsMotorFile(testCase)
            a = tuned_setup_lag_35ms_tilt_3deg().tuned_setup_lag_35ms_tilt_3deg;
            b = tuned_setup_lag_65ms_tilt_3deg().tuned_setup_lag_65ms_tilt_3deg;
            testCase.verifyEqual(b.motor_params, "motor_params_lag_65ms");
            testCase.verifyEqual(rmfield(b, "motor_params"), rmfield(a, "motor_params"));
            testCase.verifyEqual(campaign_limits("tuned_setup_lag_65ms_tilt_3deg"), campaign_limits("tuned_setup_lag_35ms_tilt_3deg"));
        end
    end
end
