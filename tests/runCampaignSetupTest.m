classdef runCampaignSetupTest < matlab.unittest.TestCase
    % run_campaign(..., "Setup", name) and tools/campaign_limits.m (issue #357): the limits of the tuned set beside docs/requirements.csv.
    % Without Setup the limits are the file as it is (the default results do not change).

    properties
        Cases
        Setup = "tuned_setup_lag_35ms_tilt_3deg"
    end

    methods (TestClassSetup)
        function setUp(testCase)
            root = fileparts(fileparts(mfilename("fullpath")));
            for folder = ["src", "tools", "config", "config/vehicle", "config/alloc", "config/ctrl", "config/estimator", ...
                    "config/profiles", "config/env", "config/power", "config/scenario"]
                testCase.applyFixture(matlab.unittest.fixtures.PathFixture(fullfile(root, folder)));
            end
            testCase.Cases = first_flight_cases();
        end
    end

    methods (Test)
        function withoutSetupTheLimitsAreTheFile(testCase)
            root = fileparts(fileparts(mfilename("fullpath")));
            file = readtable(fullfile(root, "docs", "requirements.csv"), "TextType", "string", "Delimiter", ",");
            testCase.verifyEqual(campaign_limits(), file);
            testCase.verifyEqual(campaign_limits(""), file);
        end

        function setupReplacesOnlyItsLimitsAndNeverLoosens(testCase)
            file = campaign_limits();
            own = limits_tuned_setup_lag_35ms_tilt_3deg().limits_tuned_setup_lag_35ms_tilt_3deg;
            tuned = campaign_limits(testCase.Setup);
            testCase.verifyEqual(tuned(:, setdiff(tuned.Properties.VariableNames, "limit")), file(:, setdiff(file.Properties.VariableNames, "limit")));
            changed = tuned.limit ~= file.limit;
            testCase.verifyEqual(file.id(changed), sort(own.id), "exactly the listed ids change");
            testCase.verifyEqual(tuned.limit(ismember(tuned.id, own.id)), own.limit(arrayfun(@(i) find(own.id == i), tuned.id(ismember(tuned.id, own.id)))));
            testCase.verifyTrue(all(file.side(changed) == "max") && all(tuned.limit(changed) < file.limit(changed)), "tighter, upper limits");
        end

        function unknownSetupIsAnError(testCase)
            testCase.verifyError(@() campaign_limits("no_such_setup"), "run_campaign:cases");
        end

        function tunedSetPassesItsLimitsInTheAttitudeSteps(testCase)
            % Two short flights on the model, motor lag 35 ms, 3 deg tilt, hover thrust for the tilt.
            list = testCase.Cases;
            cases = list(ismember([list.name], ["roll_step", "yaw_step"]));
            [results, gates] = run_campaign(cases, 1, Setup=testCase.Setup);
            testCase.log(1, formattedDisplayText(gates));
            testCase.verifyTrue(all(results.pass), "every limit of the tuned set holds");
            testCase.verifyEqual(gates.limit(gates.id == "FF-17"), 15);
            testCase.verifyEqual(gates.limit(gates.id == "FF-14"), 0.1, "a limit that the setup does not list stays");
        end
    end
end
