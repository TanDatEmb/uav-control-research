classdef ctrlLandDetectorTest < matlab.unittest.TestCase
    % Land detector (issue #55): ctrl.landDetector and landDetectorInit against PX4 v1.18.0 MulticopterLandDetector.cpp.
    % frozen() is a literal copy of the PX4 v1.18.0 defaults (hover 0.5), params() the effective x500_corrected config.
    % Ticks are at t_us = 1e6 + k 20000. Unless stated: detector from landDetectorInit(p, true) (in the air), armed, at
    % rest, throttle 0.15, velocity setpoint z 0.4 m/s (descending), no hover thrust estimate.
    % With the 1/3 s hysteresis the states rise at k 17 (ground contact), 34 (maybe landed) and 51 (landed).

    methods (TestClassSetup)
        function addFolders(testCase)
            root = fileparts(fileparts(mfilename("fullpath")));
            for folder = ["src", "tests", "config/ctrl", "config/vehicle", "config/alloc", "config/profiles"]
                testCase.applyFixture(matlab.unittest.fixtures.PathFixture(fullfile(root, folder)));
            end
        end
    end

    methods (Test)
        function landDetectedAfterHysteresis(testCase)
            [first, out] = ctrlLandDetectorTest.runTicks(60);
            testCase.verifyEqual(first, [17 34 51]);
            testCase.verifyEqual(out.timestamp, uint64(1000000 + 59 * 20000));
            testCase.verifyEqual([out.has_low_throttle out.vertical_movement out.horizontal_movement out.rotational_movement], ...
                [true false false false]);
        end

        function noContactWithoutDescendSetpoint(testCase)
            testCase.verifyEqual(ctrlLandDetectorTest.runTicks(100, "SpVz", NaN), [NaN NaN NaN]);
            testCase.verifyEqual(ctrlLandDetectorTest.runTicks(100, "SpVz", 0.27), [NaN NaN NaN], "below 1.1 x 0.25 m/s");
            testCase.verifyEqual(ctrlLandDetectorTest.runTicks(100, "SpVz", 0.28), [17 34 51]);
        end

        function noLandingWhileClimbing(testCase)
            testCase.verifyEqual(ctrlLandDetectorTest.runTicks(500, "Vz", -0.5, "Throttle", 0.73, "SpVz", -0.5), [NaN NaN NaN]);
        end

        function lowButNotMinimumThrust(testCase)
            testCase.verifyEqual(ctrlLandDetectorTest.runTicks(200, "Throttle", 0.2), [17 NaN NaN]);
        end

        function takeoffDetectedAtOnce(testCase)
            s = ctrl.landDetectorInit(ctrlLandDetectorTest.frozen(), false);
            out = ctrlLandDetectorTest.step(s, 0, "Throttle", 0.2);
            testCase.verifyEqual([out.ground_contact out.maybe_landed out.landed], [true false false]);
        end

        function landedWidensThresholds(testCase)
            landed = ctrl.landDetectorInit(ctrlLandDetectorTest.frozen(), false);
            all3 = @(out) [out.ground_contact out.maybe_landed out.landed];
            out = ctrlLandDetectorTest.step(landed, 0, "Vz", -0.6);
            testCase.verifyEqual(all3(out), [true true true], "2.5 x 0.25 m/s");
            testCase.verifyFalse(out.vertical_movement);
            out = ctrlLandDetectorTest.step(landed, 0, "Vz", -0.7);
            testCase.verifyEqual(all3(out), [false false false]);
            testCase.verifyTrue(out.vertical_movement);
            rates = {[1; 0; 0], [0; 1; 0], [0.6; 0.8; 0]};
            for i = 1:3
                out = ctrlLandDetectorTest.step(landed, 0, "Rates", deg2rad(45) * rates{i});
                testCase.verifyEqual(all3(out), [true true true], "45 deg/s, axis case " + i);
                testCase.verifyFalse(out.rotational_movement);
                out = ctrlLandDetectorTest.step(landed, 0, "Rates", deg2rad(55) * rates{i});
                testCase.verifyEqual(all3(out), [true false false], "55 deg/s, axis case " + i);
                testCase.verifyTrue(out.rotational_movement);
            end
            out = ctrlLandDetectorTest.step(landed, 0, "Rates", [0; 0; 3]);
            testCase.verifyFalse(out.rotational_movement, "yaw rate is not counted");
            testCase.verifyEqual(ctrlLandDetectorTest.runTicks(60, "Rates", [deg2rad(25); 0; 0]), [17 NaN NaN], "20 deg/s in the air");
        end

        function freefallBlocksMaybeLanded(testCase)
            testCase.verifyEqual(ctrlLandDetectorTest.runTicks(200, "Accel", [0; 0; -1]), [17 NaN NaN]);
            testCase.verifyEqual(ctrlLandDetectorTest.runTicks(60, "Accel", [0; 0; -2.1]), [17 34 51], "not free fall");
        end

        function landedNeedsNoDescendSetpoint(testCase)
            % On the ground without a descent setpoint: the states hold while maybe landed or landed. More thrust clears
            % maybe landed and landed at once; ground contact then needs the descent again from the next tick.
            s = ctrl.landDetectorInit(ctrlLandDetectorTest.frozen(), false);
            [out, s] = ctrlLandDetectorTest.step(s, 0, "SpVz", NaN);
            testCase.verifyEqual([out.ground_contact out.maybe_landed out.landed], [true true true]);
            [out, s] = ctrlLandDetectorTest.step(s, 1, "SpVz", NaN, "Throttle", 0.2);
            testCase.verifyEqual([out.ground_contact out.maybe_landed out.landed], [true false false]);
            out = ctrlLandDetectorTest.step(s, 2, "SpVz", NaN, "Throttle", 0.2);
            testCase.verifyEqual([out.ground_contact out.maybe_landed out.landed], [false false false]);
        end

        function maybeLandedDropsTheDescendRequirement(testCase)
            % The setpoint goes away after maybe landed rose (k 34): landed still follows at k 51.
            s = ctrl.landDetectorInit(ctrlLandDetectorTest.frozen(), true);
            for k = 0:51
                spVz = 0.4;
                if k > 34, spVz = NaN; end
                [out, s] = ctrlLandDetectorTest.step(s, k, "SpVz", spVz);
            end
            testCase.verifyEqual([out.ground_contact out.maybe_landed out.landed], [true true true]);
        end

        function freefallTakesThreeTenthsOfASecond(testCase)
            % Maybe landed rises at k 34. Free fall (300 ms, 15 ticks) starting at k 19 blocks it; starting at k 20 it is
            % one tick late.
            for onset = [19 20]
                s = ctrl.landDetectorInit(ctrlLandDetectorTest.frozen(), true);
                maybe = false(1, 40);
                for k = 0:39
                    accel = [0; 0; -9.80665];
                    if k >= onset, accel = [0; 0; -1]; end
                    [out, s] = ctrlLandDetectorTest.step(s, k, "Accel", accel);
                    maybe(k + 1) = out.maybe_landed;
                end
                testCase.verifyEqual(find(maybe) - 1, repmat(34, 1, onset - 19), "free fall from k " + onset);
            end
        end

        function disarmedIsLanded(testCase)
            % From the ground start: disarmed stays landed although the same inputs armed clear all three states.
            s = ctrl.landDetectorInit(ctrlLandDetectorTest.frozen(), false);
            moving = {"Vz", -2, "Throttle", 0.7, "Rates", [3; 3; 0], "SpVz", NaN};
            out = ctrlLandDetectorTest.step(s, 0, "Armed", false, moving{:});
            testCase.verifyEqual([out.ground_contact out.maybe_landed out.landed], [true true true]);
            out = ctrlLandDetectorTest.step(s, 0, moving{:});
            testCase.verifyEqual([out.ground_contact out.maybe_landed out.landed], [false false false], "armed");
            % From in the air, disarm passes the hysteresis: each state follows !armed, none waits for the one before.
            testCase.verifyEqual(ctrlLandDetectorTest.runTicks(60, "Armed", false, moving{:}), [17 17 17]);
        end

        function thresholdsFromParams(testCase)
            p = ctrlLandDetectorTest.params();
            low = p.MPC_THR_MIN + 0.3 * (p.MPC_THR_HOVER - p.MPC_THR_MIN);
            least = p.MPC_THR_MIN + 0.1 * (p.MPC_THR_HOVER - p.MPC_THR_MIN);
            testCase.verifyEqual([low least], [0.261 0.167], "AbsTol", 1e-9);
            testCase.verifyEqual(ctrlLandDetectorTest.runTicks(60, "P", p, "Throttle", low - 1e-9), [17 NaN NaN]);
            testCase.verifyEqual(ctrlLandDetectorTest.runTicks(60, "P", p, "Throttle", low + 1e-9), [NaN NaN NaN]);
            testCase.verifyEqual(ctrlLandDetectorTest.runTicks(60, "P", p, "Throttle", least - 1e-9), [17 34 51]);
            testCase.verifyEqual(ctrlLandDetectorTest.runTicks(60, "P", p, "Throttle", least + 1e-9), [17 NaN NaN]);
        end

        function lostEstimateHoldsForOneSecond(testCase)
            % PX4: the share 0.6 lasts until 1 s after the last estimate (0.6), the value of that estimate stays.
            % low: 0.12 + 0.48 x 0.6 = 0.408, then 0.12 + 0.48 x 0.3 = 0.264 (0.234 with MPC_THR_HOVER 0.5).
            low = @(throttle) ctrlLandDetectorTest.lowAfterLoss(throttle, 60, @(k) NaN);
            testCase.verifyEqual(find(~low(0.4), 1) - 1, 50, "k = 50 is 1 s after the last estimate");
            testCase.verifyTrue(all(low(0.26)), "the last estimate stays the hover thrust");
            testCase.verifyEqual(find(~low(0.27), 1) - 1, 50);
        end

        function descentKeepsTheShareOfALostEstimate(testCase)
            % PX4 _in_descend: the share stays 0.6 while a descent is commanded; the setpoint of the tick before counts.
            sp = @(k) 0.4 - 0.8 * (k >= 100);   % descends for k < 100, then climbs
            low = ctrlLandDetectorTest.lowAfterLoss(0.4, 120, sp);
            testCase.verifyEqual(find(~low, 1) - 1, 101);
        end

        function anOldMessageDoesNotRenewTheEstimate(testCase)
            % An estimator that stopped publishing leaves its last message, valid, on the line: 1 s later it no longer counts.
            p = ctrlLandDetectorTest.frozen();
            s = ctrl.landDetectorInit(p, true);
            hover = struct("timestamp", uint64(1000000), "hover_thrust", 0.6, "valid", true);
            low = false(1, 60);
            for k = 0:59
                t = uint64(1000000 + k * 20000);
                lpos = struct("timestamp", t, "v_xy_valid", true, "v_z_valid", true, "z_valid", true, "vx", 0, "vy", 0, "vz", 0, "z_deriv", 0);
                [out, s] = models.landDetectorStep(lpos, struct("xyz", zeros(3, 1)), struct("xyz", [0; 0; -9.80665]), [0; 0; -0.4], ...
                    struct("timestamp", t, "velocity", NaN(3, 1)), true, hover, s, p);
                low(k + 1) = out.has_low_throttle;
            end
            testCase.verifyEqual(find(~low, 1) - 1, 50);
        end

        function hoverEstimateRaisesTheLowThrottleThreshold(testCase)
            % low: 0.12 + 0.38 x 0.3 = 0.234 without an estimate, 0.12 + 0.48 x 0.6 = 0.408 with estimate 0.6.
            testCase.verifyEqual(ctrlLandDetectorTest.runTicks(60, "Throttle", 0.4), [NaN NaN NaN]);
            testCase.verifyEqual(ctrlLandDetectorTest.runTicks(60, "Throttle", 0.4, "Hover", 0.6), [17 NaN NaN]);
            testCase.verifyEqual(ctrlLandDetectorTest.runTicks(60, "Throttle", 0.41, "Hover", 0.6), [NaN NaN NaN]);
            % minimum thrust: 0.12 + 0.48 x 0.1 = 0.168 with the estimate.
            testCase.verifyEqual(ctrlLandDetectorTest.runTicks(60, "Throttle", 0.165, "Hover", 0.6), [17 34 51]);
            testCase.verifyEqual(ctrlLandDetectorTest.runTicks(60, "Throttle", 0.165), [17 NaN NaN]);
        end

        function nanThrustIsZeroThrottle(testCase)
            testCase.verifyEqual(ctrlLandDetectorTest.runTicks(60, "Throttle", NaN), [17 34 51]);
        end

        function movementBlocksGroundContact(testCase)
            [first, out] = ctrlLandDetectorTest.runTicks(60, "Vx", 1.2, "Vy", 1);
            testCase.verifyEqual(first, [NaN NaN NaN], "1.56 m/s horizontal");
            testCase.verifyTrue(out.horizontal_movement);
            testCase.verifyEqual(ctrlLandDetectorTest.runTicks(60, "Vx", 1, "Vy", 1), [17 34 51], "1.41 m/s");
            testCase.verifyEqual(ctrlLandDetectorTest.runTicks(60, "Vx", 3, "VxyValid", false), [17 34 51]);
            testCase.verifyEqual(ctrlLandDetectorTest.runTicks(60, "Vz", 0.3), [NaN NaN NaN]);
            testCase.verifyEqual(ctrlLandDetectorTest.runTicks(60, "Vz", 0.3, "ZDeriv", 0.1), [17 34 51], "a quiet z_deriv is enough");
            testCase.verifyEqual(ctrlLandDetectorTest.runTicks(60, "Vz", 0.1, "ZDeriv", 0.3), [17 34 51], "a quiet vz is enough");
            testCase.verifyEqual(ctrlLandDetectorTest.runTicks(60, "ZValid", false, "ZDeriv", 0, "Vz", 0.3), [NaN NaN NaN]);
        end

        function withoutVerticalVelocityMaybeLandedNeedsEightSeconds(testCase)
            % minimum thrust for 8 s (k 400), then maybe landed (k 417) and landed (k 434).
            testCase.verifyEqual(ctrlLandDetectorTest.runTicks(450, "VzValid", false), [17 417 434]);
        end

        function zVelMaxClamp(testCase)
            p = ctrlLandDetectorTest.frozen();
            p.MPC_LAND_SPEED = 0.24;   % z_vel_max = 0.24 / 1.2 = 0.2
            testCase.verifyEqual(ctrlLandDetectorTest.runTicks(60, "P", p, "Vz", 0.21, "SpVz", 0.23), [NaN NaN NaN]);
            testCase.verifyEqual(ctrlLandDetectorTest.runTicks(60, "P", p, "Vz", 0.19, "SpVz", 0.23), [17 34 51]);
            testCase.verifyEqual(ctrlLandDetectorTest.runTicks(60, "P", p, "Vz", 0.19, "SpVz", 0.21), [NaN NaN NaN]);
            p = ctrlLandDetectorTest.frozen();
            p.MPC_LAND_CRWL = 0.12;    % z_vel_max = 0.1
            testCase.verifyEqual(ctrlLandDetectorTest.runTicks(60, "P", p, "Vz", 0.11), [NaN NaN NaN]);
            testCase.verifyEqual(ctrlLandDetectorTest.runTicks(60, "P", rmfield(p, "MPC_LAND_CRWL"), "Vz", 0.11), [17 34 51], ...
                "MPC_LAND_CRWL is fixed at 0.3 and may be absent");
        end

        function badInputsAreRejected(testCase)
            p = ctrlLandDetectorTest.frozen();
            s = ctrl.landDetectorInit(p, true);
            testCase.verifyError(@() ctrlLandDetectorTest.step(s, 0, "Armed", 1), "ctrl:input");
            testCase.verifyError(@() ctrlLandDetectorTest.step(s, 0, "P", rmfield(p, "LNDMC_ROT_MAX")), "ctrl:params");
            testCase.verifyError(@() ctrl.landDetectorInit(p, 1), "ctrl:input");
        end
    end

    methods (Static, Access = private)
        function p = frozen()
            p = struct("MPC_THR_MIN", 0.12, "MPC_THR_HOVER", 0.5, "MPC_LAND_SPEED", 0.7, "MPC_LAND_CRWL", 0.3, ...
                "LNDMC_Z_VEL_MAX", 0.25, "LNDMC_XY_VEL_MAX", 1.5, "LNDMC_ROT_MAX", 20);
        end

        function p = params()
            p = px4test.effectiveParams("x500_corrected");
        end

        function [out, s] = step(s, k, varargin)
            o = struct("P", ctrlLandDetectorTest.frozen(), "Armed", true, "Hover", NaN, "Throttle", 0.15, "SpVz", 0.4, ...
                "Vx", 0, "Vy", 0, "Vz", 0, "ZDeriv", [], "ZValid", true, "VzValid", true, "VxyValid", true, ...
                "Rates", zeros(3, 1), "Accel", [0; 0; -9.80665]);
            for i = 1:2:numel(varargin)
                assert(isfield(o, varargin{i}), "unknown option %s", varargin{i});
                o.(varargin{i}) = varargin{i + 1};
            end
            if isempty(o.ZDeriv), o.ZDeriv = o.Vz; end
            t = uint64(1000000 + k * 20000);
            lpos = struct("timestamp", t, "v_xy_valid", o.VxyValid, "v_z_valid", o.VzValid, "z_valid", o.ZValid, ...
                "vx", o.Vx, "vy", o.Vy, "vz", o.Vz, "z_deriv", o.ZDeriv);
            sp = struct("timestamp", t, "velocity", [NaN; NaN; o.SpVz]);
            [out, s] = ctrl.landDetector(lpos, struct("xyz", o.Rates), struct("xyz", o.Accel), ...
                struct("xyz", [0; 0; -o.Throttle]), sp, o.Armed, o.Hover, s, o.P);
        end

        function low = lowAfterLoss(throttle, n, descent)
            % has_low_throttle over n ticks: estimate 0.6 at k 0, none after it; descent(k) is the vertical velocity setpoint.
            s = ctrl.landDetectorInit(ctrlLandDetectorTest.frozen(), true);
            low = false(1, n);
            for k = 0:n - 1
                hover = NaN;
                if k == 0, hover = 0.6; end
                [out, s] = ctrlLandDetectorTest.step(s, k, "Throttle", throttle, "Hover", hover, "SpVz", descent(k));
                low(k + 1) = out.has_low_throttle;
            end
        end

        function [first, out] = runTicks(n, varargin)
            % n ticks from the in-air init; first = the first k of ground contact, maybe landed and landed (NaN never).
            p = ctrlLandDetectorTest.frozen();
            at = find(strcmp(string(varargin(1:2:end)), "P"), 1);
            if ~isempty(at), p = varargin{2 * at}; end
            s = ctrl.landDetectorInit(p, true);
            first = NaN(1, 3);
            for k = 0:n - 1
                [out, s] = ctrlLandDetectorTest.step(s, k, varargin{:});
                now = [out.ground_contact out.maybe_landed out.landed];
                first(isnan(first) & now) = k;
            end
        end
    end
end
