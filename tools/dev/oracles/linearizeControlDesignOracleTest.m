classdef linearizeControlDesignOracleTest < matlab.unittest.TestCase
    % Dev oracle (issue #103, Q33), not run by check: linearize_hover against Simulink Control Design linearize on a
    % small model (one integrator, one MATLAB Function block that calls the same src/ functions) at the hover trim.
    % Run from the repo root: runtests("tools/dev/oracles"). Prints the maximum differences.
    % Both tools use a central difference, so both return the mean of the two rotor-lag slopes (see linearize_hover).

    properties (Constant)
        Bound = 1e-6;   % relative to the largest entry of the matrix part
    end

    methods (TestClassSetup)
        function needsProducts(testCase)
            testCase.assumeTrue(license("test", "Simulink_Control_Design") && exist("linearize", "file") > 0, ...
                "Skipped: Simulink Control Design is missing.");
            root = fileparts(fileparts(fileparts(fileparts(mfilename("fullpath")))));
            for folder = ["src", "tools", "config/vehicle"]
                testCase.applyFixture(matlab.unittest.fixtures.PathFixture(fullfile(root, folder)));
            end
            testCase.applyFixture(matlab.unittest.fixtures.WorkingFolderFixture);   % generated files
        end
    end

    methods (Test)
        function matchesSimulinkControlDesign(testCase)
            [A, B, trim] = linearize_hover(struct());
            [As, Bs] = testCase.linearizeModel(trim);
            testCase.assertSize(As, size(A));
            testCase.assertSize(Bs, size(B));
            rigid = 1:13;
            speeds = 14:17;
            parts = {"A, rigid-body states", A(rigid, rigid) - As(rigid, rigid), A(rigid, rigid); ...
                "A, rotor speeds to rigid body", A(rigid, speeds) - As(rigid, speeds), A(rigid, speeds); ...
                "A, rotor lag rows", A(speeds, :) - As(speeds, :), A(speeds, :); ...
                "B", B - Bs, B};
            for k = 1:size(parts, 1)
                worst = max(abs(parts{k, 2}), [], "all");
                largest = max(abs(parts{k, 3}), [], "all");
                fprintf("%s: max abs difference %.3g, largest entry %.4g, ratio %.3g\n", parts{k, 1}, worst, largest, worst / largest);
                testCase.verifyLessThanOrEqual(worst, testCase.Bound * largest, parts{k, 1});
            end
        end
    end

    methods
        function [A, B] = linearizeModel(testCase, trim)
            mdl = "oracle_linearize";
            new_system(mdl);
            testCase.addTeardown(@() close_system(mdl, 0));
            set_param(mdl, "DefaultParameterBehavior", "Inlined");
            workspace = get_param(mdl, "ModelWorkspace");
            p = trim.p;
            p.environment = trim.environment(trim.x);
            p.power = trim.power;
            assignin(workspace, "p", p);
            assignin(workspace, "x0", [trim.x; trim.rotor_speed_rad_s]);
            add_block("simulink/Sources/In1", mdl + "/u", "PortDimensions", "4");
            add_block("simulink/Continuous/Integrator", mdl + "/x", "InitialCondition", "x0");
            add_block("simulink/Sinks/Out1", mdl + "/y");
            add_block("simulink/User-Defined Functions/MATLAB Function", mdl + "/f");
            chart = sfroot().find("-isa", "Stateflow.EMChart", "Path", char(mdl + "/f"));
            chart.Script = char(strjoin([ ...
                "function dx = f(x, u, p)"
                "    n = 4;"
                "    omega = x(14:17);"
                "    none = struct('force_frd_n', zeros(3, 1), 'torque_frd_nm', zeros(3, 1));"
                "    s = propulsion.rotorArrayStepInit(p.rotor, omega);"
                "    ref = NaN(16, 1);"
                "    ref(1:n) = omega;"
                "    w = propulsion.rotorArrayStep(ref, s, p.environment, p.power, p.rotor, p.propulsion, 1e-5);"
                "    [force, torque] = plant.wrenchSum(w, p.rotor, none, none);"
                "    ref(1:n) = u;"
                "    [~, t1] = propulsion.rotorArrayStep(ref, s, p.environment, p.power, p.rotor, p.propulsion, 1e-5);"
                "    [~, t2] = propulsion.rotorArrayStep(ref, s, p.environment, p.power, p.rotor, p.propulsion, 5e-6);"
                "    domega = 2 * (t2.rotor_speed_rad_s(1:n) - omega) / 5e-6 - (t1.rotor_speed_rad_s(1:n) - omega) / 1e-5;"
                "    dx = [plant.rigidBodyDerivative(x(1:13), force, torque, p.vehicle); domega];"
                "end"], newline));
            data = chart.find("-isa", "Stateflow.Data", "Name", "p");
            data.Scope = "Parameter";
            data.Tunable = false;
            data = chart.find("-isa", "Stateflow.Data", "Name", "dx");
            data.Props.Array.Size = "17";
            add_line(mdl, "x/1", "f/1");
            add_line(mdl, "u/1", "f/2");
            add_line(mdl, "f/1", "x/1");
            add_line(mdl, "x/1", "y/1");
            op = operpoint(mdl);
            op.States(1).x = [trim.x; trim.rotor_speed_rad_s];
            op.Inputs(1).u = trim.rotor_speed_rad_s;
            sys = linearize(char(mdl), op, linearizeOptions("BlockReduction", "off"));   % off: keeps q_w, which drives nothing
            A = sys.A;
            B = sys.B;
        end
    end
end
