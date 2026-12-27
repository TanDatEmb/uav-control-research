classdef propulsionEscStatusCodegenTest < matlab.unittest.TestCase
    % Code generation of the ESC telemetry (issue #343): the MEX must give the MATLAB result, and a hand value.

    methods (TestClassSetup)
        function addFolders(testCase)
            root = fileparts(fileparts(mfilename("fullpath")));
            for folder = ["src", "config/vehicle"]
                testCase.applyFixture(matlab.unittest.fixtures.PathFixture(fullfile(root, folder)));
            end
            [licensed, why] = coder_license("matlab");
            testCase.assumeTrue(licensed, why);
            fixture = testCase.applyFixture(matlab.unittest.fixtures.TemporaryFolderFixture);
            testCase.applyFixture(matlab.unittest.fixtures.CurrentFolderFixture(fixture.Folder));
        end
    end

    methods (Test)
        function escStatusMatchesMatlab(testCase)
            dt = 0.00025;
            p = esc_status_params().esc_status_params;
            rotor = rotor_params().p_rotor;
            slots = @(x) [x; NaN(8, 1)];
            power = struct("bus_voltage_v", 14.8);
            sample = @(k) propulsion.rotorTelemetry(slots(500 + k * [1; 2; 3; -1]), slots(ones(4, 1)), slots(ones(4, 1)), ...
                slots(0.01 * k * [1; -1; 2; 3]), slots(zeros(4, 1)), slots([25; 25.5; 30; 26]), [true(4, 1); false(8, 1)]);
            codegen("-config:mex", "propulsion.escStatusStepInit", "-args", {p, dt}, "-o", "escStatusStepInitMex");
            sM = propulsion.escStatusStepInit(p, dt);
            testCase.verifyEqual(escStatusStepInitMex(p, dt), sM);
            sC = sM;
            codegen("-config:mex", "propulsion.escStatusStep", "-args", {sample(0), power, 0, sM, rotor, p, dt}, ...
                "-o", "escStatusStepMex");
            testCase.addTeardown(@() clear("escStatusStepMex", "escStatusStepInitMex"));
            p.level.esc_status = propulsion.EscStatusModel.none;
            [status, first] = escStatusStepMex(sample(0), power, 0, sC, rotor, p, dt);
            testCase.verifyEqual(first, sC, "level none changes nothing");
            testCase.verifyEqual(status, sC.esc_status);
            p.level.esc_status = propulsion.EscStatusModel.can;
            for wait = [0, 0.02, 0.002]   % the last one is the default, for the hand values
                p.esc_status_delay_s = wait;
                sM = propulsion.escStatusStepInit(p, dt);
                sC = escStatusStepInitMex(p, dt);
                testCase.assertEqual(sC, sM);
                for k = 0:250
                    power.bus_voltage_v = 16 - k / 100;
                    [statusM, sM] = propulsion.escStatusStep(sample(k), power, k * dt, sM, rotor, p, dt);
                    [statusC, sC] = escStatusStepMex(sample(k), power, k * dt, sC, rotor, p, dt);
                    testCase.assertEqual(statusC, statusM);
                    testCase.assertEqual(sC, sM);
                end
            end
            % Samples at 0, 80, 160 and 240, each published 8 steps later: the last one is that of step 240.
            testCase.verifyEqual(statusC.counter, uint16(4));
            testCase.verifyEqual(statusC.timestamp, uint64(62000));
            testCase.verifyEqual(statusC.esc(1).esc_rpm, int32(7066), "740 rad/s");
            testCase.verifyEqual(statusC.esc(1).esc_voltage, 13.6, "AbsTol", 1e-12);
        end
    end
end
