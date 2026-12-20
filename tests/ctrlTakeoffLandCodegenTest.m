classdef ctrlTakeoffLandCodegenTest < matlab.unittest.TestCase
    % ctrl.takeoffStep, landDetector, flightSequencer and their Init functions must be code-generable and the mex must
    % match MATLAB at 1e-12 over a 500-step sweep through all takeoff states. The sensor inputs of step k do not depend
    % on the outputs; the arming, takeoff state and land detector outputs are chained as the loop chains them.

    methods (TestClassSetup)
        function addFolders(testCase)
            root = fileparts(fileparts(mfilename("fullpath")));
            for folder = ["src", "config", "config/ctrl"]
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
        function sixFunctionsGenerateAndMatchMatlab(testCase)
            p = px4_default_gains().px4_default_gains;
            p.MPC_THR_HOVER = 0.59;
            p.MPC_LAND_CRWL = 0.3;
            sc = scenario_first_flight().scenario_first_flight;
            sc.phase_end_s = [6 7 8];

            tko = ctrl.takeoffStepInit(p, false);
            land = ctrl.landDetectorInit(p, false);
            seq = ctrl.flightSequencerInit(p, sc);
            [lpos, ang, accel, thrust, sp] = ctrlTakeoffLandCodegenTest.inputs(0);
            landed = struct("timestamp", uint64(0), "ground_contact", true, "maybe_landed", true, "landed", true, ...
                "has_low_throttle", true, "vertical_movement", false, "horizontal_movement", false, "rotational_movement", false);
            codegen("-config:mex", "ctrl.takeoffStepInit", "-args", {p, false}, "-o", "tkoInitMex");
            codegen("-config:mex", "ctrl.landDetectorInit", "-args", {p, false}, "-o", "landInitMex");
            codegen("-config:mex", "ctrl.flightSequencerInit", "-args", {p, sc}, "-o", "seqInitMex");
            codegen("-config:mex", "ctrl.takeoffStep", "-args", {false, false, sp, lpos, tko, p, 0.02}, "-o", "tkoMex");
            codegen("-config:mex", "ctrl.landDetector", "-args", {lpos, ang, accel, thrust, sp, false, 0, land, p}, "-o", "landMex");
            codegen("-config:mex", "ctrl.flightSequencer", "-args", {lpos, landed, seq, p, sc}, "-o", "seqMex");
            testCase.addTeardown(@() clear("tkoInitMex", "landInitMex", "seqInitMex", "tkoMex", "landMex", "seqMex"));
            for inAir = [false true]
                testCase.verifyEqual(tkoInitMex(p, inAir), ctrl.takeoffStepInit(p, inAir));
                testCase.verifyEqual(landInitMex(p, inAir), ctrl.landDetectorInit(p, inAir));
            end
            testCase.verifyEqual(seqInitMex(p, sc), seq);

            tkoC = tko; landC = land; seqC = seq;
            states = zeros(1, 500);
            for k = 1:500
                [lpos, ang, accel, thrust, sp, hover] = ctrlTakeoffLandCodegenTest.inputs(k);
                [spM, armedM, seq] = ctrl.flightSequencer(lpos, landed, seq, p, sc);
                [spC, armedC, seqC] = seqMex(lpos, landed, seqC, p, sc);
                testCase.verifyEqual(spC, spM, "AbsTol", 1e-12, "trajectory setpoint, k = " + k);
                testCase.verifyEqual(armedC, armedM, "armed, k = " + k);
                testCase.verifyEqual(seqC, seq, "AbsTol", 1e-12, "sequencer state, k = " + k);
                if k > 300   % the landing segment commands a descent
                    sp.position = [0; 0; NaN];
                    sp.velocity = [NaN; NaN; 0.4];
                else
                    sp = spM;
                end
                [statusM, speedM, tko] = ctrl.takeoffStep(armedM.armed, landed.landed, sp, lpos, tko, p, 0.02);
                [statusC, speedC, tkoC] = tkoMex(armedM.armed, landed.landed, sp, lpos, tkoC, p, 0.02);
                testCase.verifyEqual(statusC, statusM, "takeoff status, k = " + k);
                testCase.verifyEqual(speedC, speedM, "AbsTol", 1e-12, "speed_up, k = " + k);
                testCase.verifyEqual(tkoC, tko, "AbsTol", 1e-12, "takeoff state, k = " + k);
                [landed, land] = ctrl.landDetector(lpos, ang, accel, thrust, sp, armedM.armed, hover, land, p);
                [landedC, landC] = landMex(lpos, ang, accel, thrust, sp, armedM.armed, hover, landC, p);
                testCase.verifyEqual(landedC, landed, "land detected, k = " + k);
                testCase.verifyEqual(landC, land, "land detector state, k = " + k);
                states(k) = double(statusM.takeoff_state);
            end
            testCase.verifyEqual(states([true diff(states) ~= 0]), [1 2 4 5 3 1], "the sweep passes all takeoff states");
        end
    end

    methods (Static, Access = private)
        function [lpos, ang, accel, thrust, sp, hover] = inputs(k)
            % Deterministic inputs: on the ground, climb (k 90..300), descent and ground contact, with disturbances.
            t = uint64(k * 20000);
            lpos = struct("timestamp", t, "x", 0.1 * sin(k / 40), "y", 0.2, "z", 0, "vx", 0, "vy", 0, "vz", 0, ...
                "z_deriv", 0, "z_valid", true, "v_xy_valid", true, "v_z_valid", true);
            throttle = 0.001;
            if k > 90 && k <= 300
                throttle = 0.6;
                lpos.vz = -0.8 * sin((k - 90) / 80);
                lpos.z_deriv = 0.9 * lpos.vz;
                lpos.vx = 2 * sin(k / 15);
            elseif k > 300 && k <= 320
                throttle = 0.3;
                lpos.vz = 0.7;
                lpos.z_deriv = 0.7;
            end
            rates = [0; 0; 0];
            if k > 100 && k <= 120
                rates = [0.7; -0.5; 0.2];
            end
            force = -9.80665;
            if k > 150 && k <= 180
                force = -0.5;       % free fall
                throttle = 0;
            end
            if k > 200 && k <= 215
                throttle = NaN;
                lpos.v_z_valid = false;
                lpos.z_valid = false;
            end
            hover = NaN;
            if k > 220 && k <= 260
                hover = 0.55;
            end
            ang = struct("timestamp", t, "timestamp_sample", t, "xyz", rates, "xyz_derivative", zeros(3, 1));
            accel = struct("timestamp", t, "timestamp_sample", t, "xyz", [0; 0; force]);
            thrust = struct("timestamp", t, "timestamp_sample", t, "xyz", [0; 0; -throttle]);
            sp = struct("timestamp", t, "position", [0; 0; -2.5], "velocity", NaN(3, 1), "acceleration", NaN(3, 1), ...
                "yaw", 0, "yawspeed", NaN);
        end
    end
end
