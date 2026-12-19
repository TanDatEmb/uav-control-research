classdef px4ParamManifestTest < matlab.unittest.TestCase
    % PX4 parameter manifest (issue #48): config/px4/px4_param_manifest.m and px4_check_params.m.
    % Defaults typed from the PX4-Autopilot v1.18.0 parameter YAML files (935addf1).

    methods (TestClassSetup)
        function addFolders(testCase)
            root = fileparts(fileparts(mfilename("fullpath")));
            for folder = ["src", "tests", "config/vehicle", "config/ctrl", "config/alloc", "config/profiles", "config/px4"]
                testCase.applyFixture(matlab.unittest.fixtures.PathFixture(fullfile(root, folder)));
            end
        end
    end

    methods (Test)
        function defaultsMatchV118(testCase)
            m = px4_param_manifest();
            expected = {"MC_ROLLRATE_P", 0.15; "MC_ROLLRATE_I", 0.2; "MC_ROLLRATE_D", 0.003; "MC_ROLL_P", 4; ...
                "MC_YAW_WEIGHT", 0.4; "MC_REF_W_N", 50; "MC_YAW_TQ_CUTOFF", 2; "MPC_XY_P", 0.95; ...
                "MPC_Z_VEL_P_ACC", 4; "MPC_XY_VEL_MAX", 12; "MPC_TILTMAX_AIR", 45; "MPC_THR_MIN", 0.12; ...
                "MPC_THR_HOVER", 0.5; "MPC_TKO_RAMP_T", 3; "MPC_LAND_SPEED", 0.7; "LNDMC_Z_VEL_MAX", 0.25; ...
                "COM_SPOOLUP_TIME", 1; "IMU_GYRO_CUTOFF", 40; "CA_ROTOR0_KM", 0.05; "CA_ROTOR0_CT", 6.5};
            testCase.verifyEqual(size(expected, 1), 20);
            for k = 1:size(expected, 1)
                row = m(m.name == expected{k, 1}, :);
                testCase.verifyEqual(height(row), 1, expected{k, 1});
                testCase.verifyEqual(row.default_v118, expected{k, 2}, expected{k, 1});
            end
        end

        function manifestRowsAreUniqueAndClassified(testCase)
            m = px4_param_manifest();
            testCase.verifyEqual(numel(unique(m.name)), height(m), "no name twice");
            testCase.verifyTrue(all(ismember(m.class, ["impl", "fixed", "later", "out"])));
            testCase.verifyTrue(all(m.module ~= "" & m.milestone ~= ""));
            % value_used is a number for every impl row except the profile ones (NaN, with the reason saying so)
            impl = m(m.class == "impl", :);
            perProfile = ["MPC_THR_HOVER"; "THR_MDL_FAC"];
            for n = 0:3
                perProfile = [perProfile; compose("CA_ROTOR%d_" + ["PX"; "PY"; "KM"], n)]; %#ok<AGROW>
            end
            testCase.verifyEqual(sort(impl.name(isnan(impl.value_used))), sort(perProfile));
        end

        function everyImplParameterIsInConfigWithItsManifestValue(testCase)
            m = px4_param_manifest();
            for profile = ["px4_v1_18_sitl", "x500_corrected"]
                p = px4test.effectiveParams(profile);
                impl = m(m.class == "impl", :);
                testCase.verifyEqual(sort(string(fieldnames(p))), sort(impl.name), profile + ": config and impl rows are the same set");
                for k = 1:height(impl)
                    if ~isnan(impl.value_used(k))
                        testCase.verifyEqual(p.(impl.name(k)), impl.value_used(k), profile + " " + impl.name(k));
                    end
                end
            end
        end

        function everyPx4NameInSrcIsImplOrFixed(testCase)
            root = fileparts(fileparts(mfilename("fullpath")));
            m = px4_param_manifest();
            allowed = m.name(m.class == "impl" | m.class == "fixed");
            found = strings(0, 1);
            files = dir(fullfile(root, "src", "**", "*.m"));
            prefix = "(?:MC|MPC|CA|IMU|LNDMC|COM|SIM_GZ|SYS|HTE|BAT|EKF2|RC|PWM|CAL|CBRK|NAV|TRIM|THR)_";
            for k = 1:numel(files)
                text = fileread(fullfile(files(k).folder, files(k).name));
                found = [found; string(regexp(text, "\\<" + prefix + "[A-Z0-9_]*[A-Z0-9]\\>", "match"))']; %#ok<AGROW>
            end
            found = unique(found);
            testCase.verifyEmpty(setdiff(found, allowed), "src/ names a PX4 parameter that is not impl or fixed");
        end

        function fixedParamRejectsOtherValue(testCase)
            testCase.verifyError(@() px4_check_params(struct("MC_AIRMODE", 1)), "px4param:unsupported");
            testCase.verifyError(@() px4_check_params(struct("CA_ROTOR_COUNT", 6)), "px4param:unsupported");
            testCase.verifyError(@() px4_check_params(struct("MPC_XY_VEL_ALL", 5)), "px4param:unsupported");
            testCase.verifyWarningFree(@() px4_check_params(struct("MC_AIRMODE", 0, "CA_ROTOR_COUNT", 4, ...
                "MPC_XY_VEL_ALL", -10, "MC_ROLLRATE_P", 0.3, "mass_kg", 2)), "the held value and impl values pass");
            testCase.verifyError(@() px4_check_params(struct("CA_SERVO_TYPO", 1)), "px4param:unsupported");
            testCase.verifyError(@() px4_check_params(struct("MC_NOT_A_PARAM", 1)), "px4param:unknown");
            testCase.verifyError(@() px4_check_params(struct("FOO_BAR", 1)), "px4param:unknown");
        end

        function outParamsAbsentFromDictionary(testCase)
            m = px4_param_manifest();
            for profile = ["px4_v1_18_sitl", "x500_corrected"]
                p = px4test.effectiveParams(profile);
                testCase.verifyWarningFree(@() px4_check_params(p), profile + " passes the checker");
                for name = string(fieldnames(p))'
                    row = find(arrayfun(@(pattern) ~isempty(regexp(name, "^" + regexprep(regexptranslate("escape", pattern), ["\\\*", "\\\?"], [".*", "."]) + "$", "once")), m.name), 1);
                    testCase.verifyTrue(ismember(m.class(row), ["impl", "fixed"]), name + " is not out or later");
                end
            end
            testCase.verifyError(@() px4_check_params(struct("PWM_MAIN_MIN1", 1000)), "px4param:unsupported");
            testCase.verifyError(@() px4_check_params(struct("MC_ACRO_R_MAX", 100)), "px4param:unsupported");
        end
    end
end
