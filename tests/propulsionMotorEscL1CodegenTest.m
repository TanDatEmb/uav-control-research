classdef propulsionMotorEscL1CodegenTest < matlab.unittest.TestCase
    % Code generation of the DC motor and ESC governor functions (issue #86): each MEX matches MATLAB within 1e-12.
    % The motor parameters are a compile-time constant, as in the model (non-tunable, ADR-0005 D31).

    properties (TestParameter)
        braking = struct("on", true, "off", false);   % a constant parameter: the other branch is not in the MEX
    end

    methods (TestClassSetup)
        function addFolders(testCase)
            root = fileparts(fileparts(mfilename("fullpath")));
            testCase.applyFixture(matlab.unittest.fixtures.PathFixture(fullfile(root, "src")));
            testCase.assumeTrue(license("test", "MATLAB_Coder") == 1 && ~isempty(which("codegen")), "MATLAB Coder needed");
        end
    end

    methods (Test)
        function functionsGenerateAndMatchMatlab(testCase, braking)
            fixture = testCase.applyFixture(matlab.unittest.fixtures.TemporaryFolderFixture);
            testCase.applyFixture(matlab.unittest.fixtures.CurrentFolderFixture(fixture.Folder));
            kQ = 0.016 * 8.54858e-6;
            dt = 0.00025;
            data = struct("motor_kv_rpm_v", 920, "winding_resistance_ohm", 0.1, "no_load_current_a", 0.4, ...
                "rotor_inertia_kg_m2", 3.196615e-5, "esc_current_max_a", 20, "esc_brake_current_max_a", 20, ...
                "esc_braking", braking);
            m = propulsion.escMotorCalibration(data, kQ, 769.43, 0.0125, 14.8);
            p = coder.Constant(m);
            codegen("-config:mex", "propulsion.escGovernorStep", "-args", {0, 0, 0, 0, 0, 0, p, 0}, "-o", "escMex");
            codegen("-config:mex", "propulsion.dcMotorCurrent", "-args", {0, false, 0, 0, p}, "-o", "currentMex");
            codegen("-config:mex", "propulsion.dcMotorSpeedStep", "-args", {0, 0, false, 0, 0, p, 0}, "-o", "speedMex");
            testCase.addTeardown(@() clear("escMex", "currentMex", "speedMex"));

            % Steps that hit both current limits, disarm and a low bus voltage.
            commands = [150, 1000, 769, 150, 0, 500, 1000];
            voltages = [14.8, 14.8, 16.8, 13, 14.8, 14.8, 11];
            omega = 0;
            integrator = 0;
            for j = 1:numel(commands)
                for k = 1:400
                    v = voltages(j);
                    [d, c, next] = propulsion.escGovernorStep(commands(j), omega, integrator, v, 1000, kQ, m, dt);
                    [dC, cC, nextC] = escMex(commands(j), omega, integrator, v, 1000, kQ, m, dt);
                    testCase.verifyEqual([dC, nextC], [d, next], "AbsTol", 1e-12);
                    testCase.verifyEqual(cC, c);
                    [im, ib] = propulsion.dcMotorCurrent(d, c, v, omega, m);
                    [imC, ibC] = currentMex(d, c, v, omega, m);
                    testCase.verifyEqual([imC, ibC], [im, ib], "AbsTol", 1e-12);
                    w = propulsion.dcMotorSpeedStep(omega, d, c, v, kQ, m, dt);
                    testCase.verifyEqual(speedMex(omega, d, c, v, kQ, m, dt), w, "RelTol", 1e-12);
                    omega = w;
                    integrator = next;
                end
            end
            testCase.verifyGreaterThan(omega, 500);
        end
    end
end
