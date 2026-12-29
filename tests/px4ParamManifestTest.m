classdef px4ParamManifestTest < matlab.unittest.TestCase
    % PX4 parameter manifest (issue #48): config/px4/px4_param_manifest.m and px4_check_params.m.
    % Defaults typed from the PX4-Autopilot v1.18.0 parameter YAML files (935addf1).

    methods (TestClassSetup)
        function addFolders(testCase)
            root = fileparts(fileparts(mfilename("fullpath")));
            for folder = ["src", "tests", "config/vehicle", "config/ctrl", "config/alloc", "config/profiles", "config/estimator", "config/px4", "config/env", "config/power"]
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
                perProfile = [perProfile; compose("CA_ROTOR%d_" + ["PX"; "PY"; "PZ"; "KM"], n)]; %#ok<AGROW>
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
            for k = 1:numel(files)
                found = [found; px4ParamManifestTest.px4Names(fileread(fullfile(files(k).folder, files(k).name)))]; %#ok<AGROW>
            end
            testCase.verifyEmpty(setdiff(unique(found), allowed), "src/ names a PX4 parameter that is not impl or fixed");
        end

        function theSourceScannerFindsPx4Names(testCase)
            % Guards against a vacuous pattern: the scanner must see names inside code and comments, whole.
            sample = "x = p.MC_ROLLRATE_P; % see MPC_XY_VEL_ALL and CA_ROTOR0_KM, not NOT_PX4 or lowercase mc_roll_p" + newline + ...
                "y = RC_MAP_ROLL + DSHOT_MIN + LNDFW_AIRSPD_MAX + LND_FLIGHT_T_HI + SENS_BOARD_ROT + THR_MDL_FAC;";
            testCase.verifyEqual(sort(px4ParamManifestTest.px4Names(sample)), sort(["MC_ROLLRATE_P"; "MPC_XY_VEL_ALL"; ...
                "CA_ROTOR0_KM"; "RC_MAP_ROLL"; "DSHOT_MIN"; "LNDFW_AIRSPD_MAX"; "LND_FLIGHT_T_HI"; "SENS_BOARD_ROT"; "THR_MDL_FAC"]));
        end

        function fixedParamRejectsOtherValue(testCase)
            testCase.verifyError(@() px4_check_params(struct("CA_METHOD", 0)), "px4param:unsupported");
            testCase.verifyError(@() px4_check_params(struct("CA_ROTOR_COUNT", 6)), "px4param:unsupported");
            testCase.verifyError(@() px4_check_params(struct("MPC_XY_VEL_ALL", 5)), "px4param:unsupported");
            testCase.verifyWarningFree(@() px4_check_params(struct("CA_METHOD", 2, "MC_AIRMODE", 1, "CA_ROTOR_COUNT", 4, ...
                "MPC_XY_VEL_ALL", -10, "MC_ROLLRATE_P", 0.3, "mass_kg", 2)), "the held value and impl values pass");
            testCase.verifyError(@() px4_check_params(struct("CA_SERVO_TYPO", 1)), "px4param:unsupported");
            testCase.verifyError(@() px4_check_params(struct("MC_NOT_A_PARAM", 1)), "px4param:unknown");
            testCase.verifyError(@() px4_check_params(struct("FOO_BAR", 1)), "px4param:unknown");
            % later class and the ? wildcard (CA_R0_SLEW, CA_R10_SLEW), first-match order (CA_ROTOR0_KM is impl, not CA_*)
            testCase.verifyError(@() px4_check_params(struct("MPC_LAND_ALT1", 10)), "px4param:unsupported");
            for name = ["CA_R0_SLEW", "CA_R10_SLEW"]   % CA_R?_SLEW and CA_R??_SLEW, both class later (not the CA_* out row)
                try
                    px4_check_params(struct(name, 0));
                    testCase.verifyFail(name + " must be rejected");
                catch failure
                    testCase.verifyEqual(string(failure.identifier), "px4param:unsupported");
                    testCase.verifySubstring(string(failure.message), "class later", name);
                end
            end
            try
                px4_check_params(struct("CA_SERVO_TYPO", 0));
                testCase.verifyFail("CA_SERVO_TYPO must be rejected");
            catch failure
                testCase.verifySubstring(string(failure.message), "class out");
            end
            testCase.verifyWarningFree(@() px4_check_params(struct("CA_ROTOR0_KM", 0.016)));
        end

        function everyFixedRowAcceptsItsValueAndRejectsAnother(testCase)
            m = px4_param_manifest();
            fixed = m(m.class == "fixed", :);
            for k = 1:height(fixed)
                testCase.verifyWarningFree(@() px4_check_params(struct(fixed.name(k), fixed.value_used(k))), fixed.name(k));
                testCase.verifyError(@() px4_check_params(struct(fixed.name(k), fixed.value_used(k) + 1)), "px4param:unsupported", fixed.name(k));
            end
        end

        function outParamsAbsentFromDictionary(testCase)
            % Every entry build_dictionary would read (config/**/*.m except config/px4 and config/scenario) passes the checker.
            root = fileparts(fileparts(mfilename("fullpath")));
            files = dir(fullfile(root, "config", "**", "*.m"));
            checked = 0;
            for k = 1:numel(files)
                skipped = string(fullfile(root, "config", ["px4", "scenario"]));
                if any(string(files(k).folder) == skipped | startsWith(string(files(k).folder), skipped + filesep))
                    continue
                end
                [~, fn] = fileparts(files(k).name);
                values = feval(fn);
                for field = reshape(string(fieldnames(values)), 1, [])
                    if isstruct(values.(field))
                        testCase.verifyWarningFree(@() px4_check_params(values.(field)), fn + "." + field);
                        checked = checked + 1;
                    end
                end
            end
            testCase.verifyGreaterThanOrEqual(checked, 8, "all config entries were visited");
            testCase.verifyError(@() px4_check_params(struct("PWM_MAIN_MIN1", 1000)), "px4param:unsupported");
            testCase.verifyError(@() px4_check_params(struct("MC_ACRO_R_MAX", 100)), "px4param:unsupported");
        end
    end

    methods (Static, Access = private)
        function names = px4Names(text)
            % Whole upper-case words that start with a PX4 parameter prefix of the manifest.
            prefix = "(?:MC|MPC|CA|IMU|LNDMC|LNDFW|LND_FLIGHT_T|COM|SIM_GZ|SYS|HTE|BAT|EKF2|RC|PWM|DSHOT|CAL|CBRK|SENS_BOARD|NAV|TRIM|THR)_";
            names = string(regexp(text, "\<" + prefix + "[A-Z0-9_]*[A-Z0-9]\>", "match"))';
        end
    end
end
