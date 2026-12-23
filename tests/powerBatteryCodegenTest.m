classdef powerBatteryCodegenTest < matlab.unittest.TestCase
    % Code generation of power.batteryStep at each level and of propulsion.batteryCurrentSum (issue #61): each MEX matches
    % MATLAB within 1e-12, plus one hand value. The parameters are compile-time constants, as in the model (ADR-0005 D31).

    properties (TestParameter)
        % level, bus voltage at 20 A, full charge, rested pack: 4 * 4.1029 - 0.016 * 20 = 16.0916 V
        Case = struct("idealSource", [0 14.8], "rint", [1 16.0916], "thevenin", [2 16.0916]);
    end

    methods (TestClassSetup)
        function addFolders(testCase)
            root = fileparts(fileparts(mfilename("fullpath")));
            for folder = ["src", "config/power", "config/vehicle"]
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
        function batteryGeneratesAndMatchesMatlab(testCase, Case)
            p = battery_params().battery_params;
            p.level.battery = power.BatteryModel(Case(1));
            s = power.batteryStepInit(p);
            sMex = s;
            name = sprintf("batteryMex%d", Case(1));
            codegen("-config:mex", "power.batteryStep", "-args", {0, s, coder.Constant(p), coder.Constant(1)}, "-o", name);
            testCase.addTeardown(@() clear(name));
            testCase.verifyEqual(feval(name, 20, s, p, 1).bus_voltage_v, Case(2), "AbsTol", 1e-12);
            for k = 1:1200   % 1 s steps down to an empty pack
                current = 18 + 6 * sin(k / 20);
                [bus, soc, s] = power.batteryStep(current, s, p, 1);
                [busMex, socMex, sMex] = feval(name, current, sMex, p, 1);
                testCase.verifyEqual([busMex.bus_voltage_v, socMex], [bus.bus_voltage_v, soc], "AbsTol", 1e-12);
            end
            testCase.verifyEqual(sMex, s, "AbsTol", 1e-12);
            testCase.verifyEqual(s.state_of_charge < 0, Case(1) > 0, "the run passes the end of the table");
        end

        function currentSumGeneratesAndMatchesMatlab(testCase)
            rotors = rotor_params().p_rotor;
            codegen("-config:mex", "propulsion.batteryCurrentSum", "-args", {zeros(12, 1), coder.Constant(rotors)}, "-o", "sumMex");
            testCase.addTeardown(@() clear("sumMex"));
            testCase.verifyEqual(sumMex([1; 2; 4; 8; nan(8, 1)], rotors), 15);
        end
    end
end
