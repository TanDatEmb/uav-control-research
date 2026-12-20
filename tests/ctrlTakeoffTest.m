classdef ctrlTakeoffTest < matlab.unittest.TestCase
    % Takeoff state machine and ramp (issue #55): ctrl.takeoffStep and takeoffStepInit against PX4 v1.18.0 Takeoff.cpp.
    % One call is updateTakeoffState followed by updateRamp. frozen() is a literal copy of the PX4 v1.18.0 defaults.
    % Ticks are at t_us = 1e6 + k 20000 with dt 20 ms. Unless stated: armed, landed, position setpoint z -2.5 m with the
    % vehicle at z 0, so a takeoff is wanted.

    properties (Constant)
        VzInit = -9.80665 / 4;   % m/s, -g / MPC_Z_VEL_P_ACC = -2.4516625
    end

    methods (TestClassSetup)
        function addFolders(testCase)
            root = fileparts(fileparts(mfilename("fullpath")));
            for folder = "src"
                testCase.applyFixture(matlab.unittest.fixtures.PathFixture(fullfile(root, folder)));
            end
        end
    end

    methods (Test)
        function rampBeforeRampupIsVzInit(testCase)
            p = ctrlTakeoffTest.frozen();
            s = ctrl.takeoffStepInit(p, false);
            [status, speedUp, s] = ctrlTakeoffTest.step(s, 0, "Armed", false);
            testCase.verifyEqual(status.takeoff_state, uint8(1));
            testCase.verifyEqual(speedUp, -2.4516625, "AbsTol", 1e-9);
            [status, speedUp, s] = ctrlTakeoffTest.step(s, 1);
            testCase.verifyEqual(status.takeoff_state, uint8(2));
            testCase.verifyEqual(speedUp, -2.4516625, "AbsTol", 1e-9);
            [status, speedUp] = ctrlTakeoffTest.step(s, 60, "SpZ", NaN);
            testCase.verifyEqual(status.takeoff_state, uint8(3));
            testCase.verifyEqual(speedUp, -2.4516625, "AbsTol", 1e-9);
        end

        function spoolupThenRampup(testCase)
            s = ctrl.takeoffStepInit(ctrlTakeoffTest.frozen(), false);
            for k = 0:49
                [status, ~, s] = ctrlTakeoffTest.step(s, k);
                testCase.verifyEqual(status.takeoff_state, uint8(2), "k = " + k);
            end
            testCase.verifyEqual(status.timestamp, uint64(1980000), "timestamp of the local position");
            status = ctrlTakeoffTest.step(s, 50);
            testCase.verifyEqual(status.takeoff_state, uint8(4), "through ready for takeoff in one call");
        end

        function rampValues(testCase)
            s = ctrl.takeoffStepInit(ctrlTakeoffTest.frozen(), false);
            for k = 0:49
                [~, ~, s] = ctrlTakeoffTest.step(s, k);
            end
            speed = zeros(1, 151);
            state = zeros(1, 151, "uint8");
            for tick = 1:151
                [status, speed(tick), s] = ctrlTakeoffTest.step(s, 49 + tick, "Landed", false);
                state(tick) = status.takeoff_state;
            end
            testCase.verifyEqual(speed(1), -2.4153180833, "AbsTol", 1e-9);
            testCase.verifyEqual(find(speed >= 0, 1), 68);
            testCase.verifyEqual(speed(68), 0.0197578333, "AbsTol", 1e-9);
            testCase.verifyEqual(speed(75), 0.27416875, "AbsTol", 1e-9);
            testCase.verifyEqual(speed(150), 3, "AbsTol", 1e-9);
            testCase.verifyEqual(state(1:150), repmat(uint8(4), 1, 150));
            testCase.verifyEqual(state(151), uint8(5), "k = 200");
            testCase.verifyEqual(speed(151), 3);
        end

        function noWantStaysReady(testCase)
            s = ctrl.takeoffStepInit(ctrlTakeoffTest.frozen(), false);
            for k = 0:80
                [status, speedUp, s] = ctrlTakeoffTest.step(s, k, "SpZ", 0);   % equal to lpos z: not above it
            end
            testCase.verifyEqual(status.takeoff_state, uint8(3));
            testCase.verifyEqual(speedUp, ctrlTakeoffTest.VzInit, "AbsTol", 1e-9);
            status = ctrlTakeoffTest.step(s, 81, "SpZ", 0.5);
            testCase.verifyEqual(status.takeoff_state, uint8(3));
        end

        function wantByPositionVelocityOrAcceleration(testCase)
            ready = ctrlTakeoffTest.readyState();
            cases = {{"SpZ", -0.01}, 4; {"SpZ", NaN, "SpVz", -0.1}, 4; {"SpZ", NaN, "SpAz", -0.1}, 4; ...
                {"SpZ", NaN, "SpVz", 0.1}, 3; {"SpZ", NaN, "SpVz", 0}, 3; {"SpZ", NaN, "SpAz", 0.1}, 3; ...
                {"SpZ", -1, "Z", -2}, 3; {"SpZ", -3, "Z", -2}, 4};
            for i = 1:size(cases, 1)
                status = ctrlTakeoffTest.step(ready, 60, cases{i, 1}{:});
                testCase.verifyEqual(status.takeoff_state, uint8(cases{i, 2}), "case " + i);
            end
        end

        function landedInFlightReturnsToReady(testCase)
            s = ctrl.takeoffStepInit(ctrlTakeoffTest.frozen(), true);
            [status, speedUp, s] = ctrlTakeoffTest.step(s, 0, "Landed", false);
            testCase.verifyEqual(status.takeoff_state, uint8(5));
            testCase.verifyEqual(speedUp, 3);
            [status, speedUp] = ctrlTakeoffTest.step(s, 1, "SpZ", NaN);
            testCase.verifyEqual(status.takeoff_state, uint8(3));
            testCase.verifyEqual(speedUp, ctrlTakeoffTest.VzInit, "AbsTol", 1e-9);
        end

        function disarmResetsState(testCase)
            p = ctrlTakeoffTest.frozen();
            s2 = ctrl.takeoffStepInit(p, false);
            [~, ~, s2] = ctrlTakeoffTest.step(s2, 0);
            s4 = ctrlTakeoffTest.readyState();
            [~, ~, s4] = ctrlTakeoffTest.step(s4, 60);
            states = {s2, ctrlTakeoffTest.readyState(), s4, ctrl.takeoffStepInit(p, true)};
            expected = [2 3 4 5];
            for i = 1:4
                testCase.verifyEqual(states{i}.state, uint8(expected(i)), "the state before disarm, case " + i);
                [status, ~, s] = ctrlTakeoffTest.step(states{i}, 70, "Armed", false, "Landed", false);
                testCase.verifyEqual(status.takeoff_state, uint8(1), "case " + i);
                status = ctrlTakeoffTest.step(s, 71);
                testCase.verifyEqual(status.takeoff_state, uint8(2), "spool-up starts again, case " + i);
            end
        end

        function rampTimeAndStepLimits(testCase)
            p = ctrlTakeoffTest.frozen();
            p.MPC_TKO_RAMP_T = 0;
            ready = ctrlTakeoffTest.readyState();
            [status, speedUp, s] = ctrlTakeoffTest.step(ready, 60, "P", p);
            testCase.verifyEqual([double(status.takeoff_state) speedUp], [4 3], "ramp time not longer than dt");
            status = ctrlTakeoffTest.step(s, 61, "P", p, "Landed", false);
            testCase.verifyEqual(status.takeoff_state, uint8(5));
            [~, speedUp] = ctrlTakeoffTest.step(ready, 60, "Dt", 1);
            testCase.verifyEqual(speedUp, ctrlTakeoffTest.VzInit + 0.04 / 3 * (3 - ctrlTakeoffTest.VzInit), "AbsTol", 1e-9, "dt <= 40 ms");
            [~, speedUp] = ctrlTakeoffTest.step(ready, 60, "Dt", 1e-4);
            testCase.verifyEqual(speedUp, ctrlTakeoffTest.VzInit + 0.002 / 3 * (3 - ctrlTakeoffTest.VzInit), "AbsTol", 1e-9, "dt >= 2 ms");
        end

        function smallVelocityGainIsLimited(testCase)
            p = ctrlTakeoffTest.frozen();
            p.MPC_Z_VEL_P_ACC = 0;
            [~, speedUp] = ctrlTakeoffTest.step(ctrl.takeoffStepInit(p, false), 0, "Armed", false, "P", p);
            testCase.verifyEqual(speedUp, -980.665, "AbsTol", 1e-9);
        end

        function badInputsAreRejected(testCase)
            p = ctrlTakeoffTest.frozen();
            s = ctrl.takeoffStepInit(p, false);
            testCase.verifyError(@() ctrlTakeoffTest.step(s, 0, "Armed", 1), "ctrl:input");
            testCase.verifyError(@() ctrlTakeoffTest.step(s, 0, "P", rmfield(p, "MPC_TKO_RAMP_T")), "ctrl:params");
            testCase.verifyError(@() ctrl.takeoffStepInit(p, 0), "ctrl:input");
            for bad = {0, -0.02, 0.02 + 0.02i}   % a cell: in one array the complex entry would make all of them complex
                testCase.verifyError(@() ctrlTakeoffTest.step(s, 0, "Dt", bad{1}), "ctrl:input", "dt = " + num2str(bad{1}));
            end
        end
    end

    methods (Static, Access = private)
        function p = frozen()
            p = struct("COM_SPOOLUP_TIME", 1, "MPC_TKO_RAMP_T", 3, "MPC_Z_VEL_P_ACC", 4, "MPC_Z_VEL_MAX_UP", 3);
        end

        function s = readyState()
            % Armed and spooled up at k = 59, no takeoff wanted yet.
            s = ctrl.takeoffStepInit(ctrlTakeoffTest.frozen(), false);
            for k = 0:59
                [~, ~, s] = ctrlTakeoffTest.step(s, k, "SpZ", NaN);
            end
        end

        function [status, speedUp, s] = step(s, k, varargin)
            o = struct("Armed", true, "Landed", true, "SpZ", -2.5, "SpVz", NaN, "SpAz", NaN, "Z", 0, "Dt", 0.02, ...
                "P", ctrlTakeoffTest.frozen());
            for i = 1:2:numel(varargin)
                assert(isfield(o, varargin{i}), "unknown option %s", varargin{i});
                o.(varargin{i}) = varargin{i + 1};
            end
            t = uint64(1000000 + k * 20000);
            lpos = struct("timestamp", t, "z", o.Z);
            sp = struct("timestamp", t, "position", [0; 0; o.SpZ], "velocity", [NaN; NaN; o.SpVz], ...
                "acceleration", [NaN; NaN; o.SpAz], "yaw", 0, "yawspeed", NaN);
            [status, speedUp, s] = ctrl.takeoffStep(o.Armed, o.Landed, sp, lpos, s, o.P, o.Dt);
        end
    end
end
