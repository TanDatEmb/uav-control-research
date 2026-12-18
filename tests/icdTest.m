classdef icdTest < matlab.unittest.TestCase
    % ICD conventions: SI units (ADR-0001 D4) and periods on the base-step grid (D6).

    properties (Constant)
        BaseStep = 0.00025;   % s, ADR-0001 D6
        SiUnits = ["s", "rad/s", "m/s^2", "m", "m/s", "Pa", "T", "V", "A", "N", "N*m", "1", "-"];
    end

    methods (Test)
        function everyUnitIsSi(testCase)
            buses = icd_buses();
            for name = reshape(string(fieldnames(buses)), 1, [])
                units = string({buses.(name).Elements.DocUnits});
                testCase.verifyTrue(all(ismember(units, testCase.SiUnits)), ...
                    name + " has a non-SI unit: " + strjoin(setdiff(units, testCase.SiUnits), ", "));
            end
        end

        function motorSpeedIsInRadPerSecond(testCase)
            elems = icd_buses().VehicleTruth.Elements;
            names = string({elems.Name});

            testCase.assertTrue(ismember("motor_speed_rad_s", names));
            element = elems(names == "motor_speed_rad_s");
            testCase.verifyEqual(string(element.DocUnits), "rad/s");
            testCase.verifyEqual(element.Dimensions, 8);
            testCase.verifyFalse(any(contains(names, "rpm", "IgnoreCase", true)));
        end

        function truthIsPublishedAtThePlantStep(testCase)
            testCase.verifyEqual(period(icd_buses().VehicleTruth), testCase.BaseStep);
        end

        function everyPeriodIsOnTheBaseStepGrid(testCase)
            for p = allPeriods()
                testCase.verifyEqual(p / testCase.BaseStep, round(p / testCase.BaseStep), "AbsTol", 1e-9);
            end
        end

        function everyPeriodIsAnIntegerMultipleOfTheShorterOnes(testCase)
            periods = sort(allPeriods());
            for i = 1:numel(periods)
                ratio = periods(i:end) / periods(i);
                testCase.verifyEqual(ratio, round(ratio), "AbsTol", 1e-9);
            end
        end
    end
end

function p = allPeriods()
buses = icd_buses();
p = cellfun(@(name) period(buses.(name)), fieldnames(buses))';
end

function p = period(bus)
tokens = regexp(string(bus.Description), "Ts=(\S+) s", "tokens", "once");
p = str2double(tokens);
end
