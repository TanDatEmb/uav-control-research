classdef rigidBodyAerospaceOracleTest < matlab.unittest.TestCase
    % Dev oracle (issue #103, Q33), not run by check: plant.rk4Step against the Aerospace Blockset 6DOF (Quaternion)
    % block, 10 s, both RK4 at 0.25 ms. Run from the repo root: runtests("tools/dev/oracles").
    % Frames: the block uses flat-earth inertial axes (down = +z) and body axes, the same as NED and FRD (ADR-0001). Its
    % quaternion (scalar first, inertial to body as a frame rotation) has the components of q_wb; the signs are aligned
    % with frames.quatAlignSign.
    % Prints the maximum differences; the bound only catches a wrong frame, sign or equation.

    properties (Constant)
        Dt = 0.00025;
        Duration = 10;
        Bound = 1e-8;   % SI units, every state
    end

    methods (TestClassSetup)
        function needsProducts(testCase)
            testCase.assumeTrue(license("test", "Aerospace_Blockset") && license("test", "Aerospace_Toolbox") ...
                && exist("aerolib6dof2", "file") == 4, "Skipped: Aerospace Blockset and Aerospace Toolbox are missing.");
            root = fileparts(fileparts(fileparts(fileparts(mfilename("fullpath")))));
            for folder = ["src", "config/vehicle"]
                testCase.applyFixture(matlab.unittest.fixtures.PathFixture(fullfile(root, folder)));
            end
            testCase.applyFixture(matlab.unittest.fixtures.WorkingFolderFixture);   % generated files
        end
    end

    methods (Test)
        function freeFall(testCase)
            % X500, tilted, moving and turning, gravity only.
            vehicle = rigid_body_params().rigid_body_params;
            q0 = frames.quatFromRotationVector([0.3; -0.4; 1.1]);
            testCase.compare("free fall", [1; 2; -100; 3; -1; -2; q0; 0.5; -0.3; 0.8], vehicle);
        end

        function torqueFreeRotation(testCase)
            % Three different moments of inertia and products of inertia, spin near the intermediate axis, no gravity.
            vehicle = struct("mass_kg", 2, "gravity_m_s2", 0, ...
                "inertia_kg_m2", [0.02 0.001 -0.002; 0.001 0.03 0.0015; -0.002 0.0015 0.045]);
            q0 = frames.quatFromRotationVector([-0.5; 0.2; 0.7]);
            testCase.compare("torque-free rotation", [zeros(6, 1); q0; 0.2; 4; 0.3], vehicle);
        end
    end

    methods
        function compare(testCase, name, x0, vehicle)
            n = round(testCase.Duration / testCase.Dt);
            x = zeros(13, n + 1);
            x(:, 1) = x0;
            for k = 1:n
                x(:, k + 1) = plant.rk4Step(x(:, k), zeros(3, 1), zeros(3, 1), testCase.Dt, vehicle);
            end
            y = testCase.simulateBlock(x0, vehicle);
            testCase.assertSize(y, size(x));
            d = abs(x - y);
            worst = [max(d(1:3, :), [], "all"), max(d(4:6, :), [], "all"), max(d(7:10, :), [], "all"), max(d(11:13, :), [], "all")];
            fprintf("%s, 10 s: max |position| %.3g m, |velocity| %.3g m/s, |q| %.3g, |rates| %.3g rad/s\n", name, worst);
            testCase.verifyGreaterThan(max(abs(x(:, end) - x0)), 0.1, "the case moves");
            testCase.verifyLessThanOrEqual(worst, testCase.Bound * ones(1, 4));
        end

        function y = simulateBlock(testCase, x0, vehicle)
            mdl = "oracle_6dof";
            new_system(mdl);
            closeModel = onCleanup(@() close_system(mdl, 0));
            [yaw, pitch, roll] = quat2angle(x0(7:10)', "ZYX");
            text = @(v) mat2str(v, 17);
            add_block("aerolib6dof2/6DOF (Quaternion)", mdl + "/body", "units", "Metric (MKS)", "mtype", "Fixed", ...
                "xme_0", text(x0(1:3)'), "Vm_0", text(frames.rotateWorldToBody(x0(7:10), x0(4:6))'), ...
                "eul_0", text([roll pitch yaw]), "pm_0", text(x0(11:13)'), "mass_0", text(vehicle.mass_kg), ...
                "inertia", text(vehicle.inertia_kg_m2));
            add_block("simulink/Sources/Constant", mdl + "/weight", ...
                "Value", text([0; 0; vehicle.mass_kg * vehicle.gravity_m_s2]));
            add_block("simulink/Math Operations/Product", mdl + "/weight_body", "Multiplication", "Matrix(*)", "Inputs", "2");
            add_block("simulink/Sources/Constant", mdl + "/moment", "Value", "[0; 0; 0]");
            add_line(mdl, "body/5", "weight_body/1");
            add_line(mdl, "weight/1", "weight_body/2");
            add_line(mdl, "weight_body/1", "body/1");
            add_line(mdl, "moment/1", "body/2");
            outputs = ["ve", "xe", "", "q", "", "", "omega"];   % ports 1 to 7; 3 Euler angles, 5 DCM_be, 6 body velocity
            for port = find(outputs ~= "")
                add_block("simulink/Sinks/To Workspace", mdl + "/" + outputs(port), "VariableName", outputs(port), ...
                    "SaveFormat", "Array", "MaxDataPoints", "inf");
                add_line(mdl, "body/" + port, outputs(port) + "/1");
            end
            out = sim(mdl, "SolverType", "Fixed-step", "Solver", "ode4", "FixedStep", text(testCase.Dt), ...
                "StopTime", text(testCase.Duration), "ReturnWorkspaceOutputs", "on");
            column = @(v) rigidBodyAerospaceOracleTest.toColumns(v);
            q = column(out.q);
            previous = x0(7:10);
            for k = 1:size(q, 2)
                previous = frames.quatAlignSign(q(:, k), previous);
                q(:, k) = previous;
            end
            y = [column(out.xe); column(out.ve); q; column(out.omega)];
        end
    end

    methods (Static)
        function v = toColumns(v)
            % To Workspace gives N x m or m x 1 x N; return m x N.
            if ismatrix(v)
                v = v';
            else
                v = reshape(v, size(v, 1), []);
            end
        end
    end
end
