classdef plantCodegenTest < matlab.unittest.TestCase
    % plant.rk4Step must be code-generable with and without the optional contact argument (issue #69, found by the
    % codegen spike #47). The mex is the same algorithm in C, so one step agrees with MATLAB to rounding: 1e-12
    % absolute on states of order 10 (relative 1e-13), far below any real difference (a swapped term is >= 1e-6).

    properties (Constant)
        Dt = 0.00025;
        Tol = 1e-12;
    end

    methods (TestClassSetup)
        function addFolders(testCase)
            root = fileparts(fileparts(mfilename("fullpath")));
            testCase.applyFixture(matlab.unittest.fixtures.PathFixture(fullfile(root, "src")));
            testCase.applyFixture(matlab.unittest.fixtures.PathFixture(fullfile(root, "config", "vehicle")));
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
        function rk4StepGeneratesWithoutContact(testCase)
            p = rigid_body_params().rigid_body_params;
            x = [1; -2; -10; 0.5; -0.3; 0.2; sqrt(0.5); 0; sqrt(0.5); 0; 0.4; -0.7; 1.1];
            F = [0.3; -0.2; -20]; T = [1e-3; -2e-3; 5e-4];

            codegen("-config:mex", "plant.rk4Step", "-args", {x, F, T, testCase.Dt, coder.Constant(p)}, "-o", "rk4Plain");
            testCase.addTeardown(@() clear("rk4Plain"));
            expected = plant.rk4Step(x, F, T, testCase.Dt, p);
            actual = rk4Plain(x, F, T, testCase.Dt, p);

            testCase.verifyLessThanOrEqual(max(abs(actual - expected)), testCase.Tol);
            testCase.verifyGreaterThan(norm(expected - x), 1e-4, "the state really moved");
        end

        function rk4StepGeneratesWithContact(testCase)
            p = rigid_body_params().rigid_body_params;
            c = ground_contact_params().ground_contact_params;
            x = plant.groundRestState(p, c);
            x(3) = x(3) + 1e-3;      % z is down: 1 mm deeper than rest, the feet push back
            x(11:13) = [0.02; -0.01; 0.03];
            F = [0.3; -0.2; -20]; T = [1e-3; -2e-3; 5e-4];

            codegen("-config:mex", "plant.rk4Step", "-args", {x, F, T, testCase.Dt, coder.Constant(p), coder.Constant(c)}, "-o", "rk4Contact");
            testCase.addTeardown(@() clear("rk4Contact"));
            expected = plant.rk4Step(x, F, T, testCase.Dt, p, c);
            actual = rk4Contact(x, F, T, testCase.Dt, p, c);

            testCase.verifyLessThanOrEqual(max(abs(actual - expected)), testCase.Tol);
            noContact = plant.rk4Step(x, F, T, testCase.Dt, p);
            testCase.verifyGreaterThan(max(abs(expected - noContact)), 1e-6, "the contact wrench really acts");
        end

        function withMassPropertiesGenerates(testCase)
            p = rigid_body_params().rigid_body_params;
            bus = struct("mass_kg", 2.5, "inertia_kg_m2", diag([0.03 0.04 0.05]), "cg_frd_m", zeros(3, 1));
            codegen("-config:mex", "plant.withMassProperties", "-args", {p, bus}, "-o", "massMex");
            testCase.addTeardown(@() clear("massMex"));
            testCase.verifyEqual(massMex(p, bus), plant.withMassProperties(p, bus));
        end

        function externalWrenchGenerates(testCase)
            base = struct("force_frd_n", [1; 0; 0], "torque_frd_nm", [0; 0; 1]);
            events = struct("start_step", [4 5], "end_step", [6 8], "force_frd_n", [0 1; 2 0; 0 0], "torque_frd_nm", [0.5 0; 0 0; 0 3]);
            codegen("-config:mex", "plant.externalWrench", "-args", {base, coder.Constant(events), 0}, "-o", "wrenchMex");
            testCase.addTeardown(@() clear("wrenchMex"));
            force = zeros(3, 10);
            torque = zeros(3, 10);
            for k = 0:9
                w = wrenchMex(base, events, k);
                testCase.verifyEqual(w, plant.externalWrench(base, events, k));
                force(:, k + 1) = w.force_frd_n;
                torque(:, k + 1) = w.torque_frd_nm;
            end
            % steps 0..9: event 1 acts at 4 and 5, event 2 at 5, 6 and 7
            testCase.verifyEqual(force, [1 1 1 1 1 2 2 2 1 1; 0 0 0 0 2 2 0 0 0 0; zeros(1, 10)]);
            testCase.verifyEqual(torque, [0 0 0 0 0.5 0.5 0 0 0 0; zeros(1, 10); 1 1 1 1 1 4 4 4 1 1]);
        end
    end
end
