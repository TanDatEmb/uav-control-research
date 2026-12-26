classdef ctrlMissionCodegenTest < matlab.unittest.TestCase
    % ctrl.gotoStep, missionSetpoint and their Init functions must be code-generable and the mex must match MATLAB at 1e-12
    % over the example mission, 50 Hz (issue #319). ctrl.missionTable runs before the simulation, not in it.

    methods (TestClassSetup)
        function addFolders(testCase)
            root = fileparts(fileparts(mfilename("fullpath")));
            for folder = ["src", "config/ctrl", "config/scenario"]
                testCase.applyFixture(matlab.unittest.fixtures.PathFixture(fullfile(root, folder)));
            end
            [licensed, why] = coder_license("matlab");
            testCase.assumeTrue(licensed, why);
        end
    end

    methods (TestMethodSetup)
        function useTemporaryFolder(testCase)
            fixture = testCase.applyFixture(matlab.unittest.fixtures.TemporaryFolderFixture);
            testCase.applyFixture(matlab.unittest.fixtures.CurrentFolderFixture(fixture.Folder));
        end
    end

    methods (Test)
        function functionsGenerateAndMatchMatlab(testCase)
            p = px4_default_gains().px4_default_gains;
            mission = mission_step_responses();
            m = ctrl.missionTable(mission.arm_time_s, mission.segments);
            s = ctrl.missionSetpointInit(p);
            g = ctrl.gotoStepInit();
            lpos = ctrlMissionCodegenTest.vehicle(0);
            landed = struct("landed", true);
            codegen("-config:mex", "ctrl.missionSetpointInit", "-args", {p}, "-o", "missionInitMex");
            codegen("-config:mex", "ctrl.gotoStepInit", "-o", "gotoInitMex");
            codegen("-config:mex", "ctrl.missionSetpoint", "-args", {lpos, landed, s, p, m, 0.02}, "-o", "missionMex");
            codegen("-config:mex", "ctrl.gotoStep", "-args", {lpos, zeros(3, 1), 0, g, p, 0.02}, "-o", "gotoMex");
            testCase.addTeardown(@() clear("missionInitMex", "gotoInitMex", "missionMex", "gotoMex"));
            testCase.verifyEqual(missionInitMex(p), s);
            testCase.verifyEqual(gotoInitMex(), g);
            sC = s;
            gC = g;
            used = zeros(1, 4750);
            for k = 0:4749
                lpos = ctrlMissionCodegenTest.vehicle(k);
                landed.landed = k < 100 || k > 4500;
                [t, a, o, armed, s] = ctrl.missionSetpoint(lpos, landed, s, p, m, 0.02);
                [tC, aC, oC, armedC, sC] = missionMex(lpos, landed, sC, p, m, 0.02);
                goal = [mod(k, 900) / 30; 5; -3];
                [w, g] = ctrl.gotoStep(lpos, goal, sin(k / 300), g, p, 0.02);
                [wC, gC] = gotoMex(lpos, goal, sin(k / 300), gC, p, 0.02);
                testCase.assertEqual({tC, aC, oC, armedC, sC, wC, gC}, {t, a, o, armed, s, w, g}, "AbsTol", 1e-12, "k = " + k);
                used(k + 1) = s.segment;
            end
            testCase.verifyEqual(unique(used), 1:numel(m.start_s), "every segment was used");
            testCase.verifyFalse(armed.armed, "disarmed at the end");
        end
    end

    methods (Static, Access = private)
        function lpos = vehicle(k)
            c = k / 100;
            lpos = struct("timestamp", uint64(k * 20000), "x", 2 * sin(c), "y", cos(c / 3), "z", -3 + sin(c / 2), "vx", 0.4 * cos(c), ...
                "vy", -0.1 * sin(c / 3), "vz", 0.1 * cos(c / 2), "ax", 0.1, "ay", -0.1, "az", 0.05, "heading", 0.1 * sin(c));
        end
    end
end
