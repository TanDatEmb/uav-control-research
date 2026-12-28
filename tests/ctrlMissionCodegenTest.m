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

    methods (Test)
        function blocksGenerateAndMatchMatlab(testCase)
            % The step functions of the blocks flight_sequencer and mc_pos_control, chained over the example mission, takeoff state flight.
            k = struct("gains", px4_default_gains().px4_default_gains);
            k.gains.MPC_THR_HOVER = 0.59;
            mission = mission_step_responses();
            k.flight_sequence = ctrl.missionTable(mission.arm_time_s, mission.segments);
            s = ctrl.missionSetpointInit(k.gains);
            c = ctrl.positionControlInit(k.gains, true);
            lpos = ctrlMissionCodegenTest.vehicle(0);
            landed = struct("landed", false, "ground_contact", false);
            status = struct("takeoff_state", uint8(5));
            [traj, att, ~, ~, ~, mode] = models.flightSequencerStep(lpos, landed, s, k.gains, k.flight_sequence, 0.02);
            codegen("-config:mex", "models.flightSequencerStep", "-args", {lpos, landed, s, k.gains, k.flight_sequence, 0.02}, "-o", "setpointMex");
            hover = ctrl.hoverThrustEstimatorInit(k.gains, hover_thrust_params().hover_thrust_params, false).hover_thrust_estimate;
            codegen("-config:mex", "models.positionControlStep", "-args", {lpos, traj, att, status, 3, mode, hover, landed, c, k.gains, 0.02}, "-o", "controlMex");
            testCase.addTeardown(@() clear("setpointMex", "controlMex"));
            sC = s;
            cC = c;
            for i = 0:4749
                lpos = ctrlMissionCodegenTest.vehicle(i);
                hover.valid = mod(i, 500) >= 250;   % none, valid, lost again
                hover.hover_thrust = 0.59 + 0.02 * sin(i / 100);
                [traj, att, armed, off, done, mode, s] = models.flightSequencerStep(lpos, landed, s, k.gains, k.flight_sequence, 0.02);
                [trajC, attC, armedC, offC, doneC, modeC, sC] = setpointMex(lpos, landed, sC, k.gains, k.flight_sequence, 0.02);
                [used, vel, c] = models.positionControlStep(lpos, traj, att, status, 3, mode, hover, landed, c, k.gains, 0.02);
                [usedC, velC, cC] = controlMex(lpos, trajC, attC, status, 3, modeC, hover, landed, cC, k.gains, 0.02);
                testCase.assertEqual({trajC, attC, modeC, armedC, offC, doneC, sC, usedC, velC, cC}, ...
                    {traj, att, mode, armed, off, done, s, used, vel, c}, "AbsTol", 1e-12, "i = " + i);
                if mode.attitude
                    testCase.assertEqual(used, att, "the mission sets the attitude");
                    testCase.assertEqual([c.vel_int, vel], zeros(3, 2), "integrators and velocity setpoint at zero");
                else
                    testCase.assertNotEqual(used.thrust_body, att.thrust_body, "the position controller sets the attitude");
                end
            end
            testCase.verifyGreaterThan(norm(c.vel_int), 0, "the integrators work outside attitude segments");
        end
    end

    methods (Static, Access = private)
        function lpos = vehicle(k)
            c = k / 100;
            lpos = struct("timestamp", uint64(k * 20000), "z_valid", true, "v_z_valid", true, "v_xy_valid", true, "xy_valid", true, "z_deriv", 0.05, "x", 2 * sin(c), "y", cos(c / 3), "z", -3 + sin(c / 2), "vx", 0.4 * cos(c), ...
                "vy", -0.1 * sin(c / 3), "vz", 0.1 * cos(c / 2), "ax", 0.1, "ay", -0.1, "az", 0.05, "heading", 0.1 * sin(c));
        end
    end
end
