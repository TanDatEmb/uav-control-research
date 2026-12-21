classdef loopExternalWrenchTest < matlab.unittest.TestCase
    % tools/run_loop.m cfg.external_wrench (issue #85): a constant ExternalWrench (FRD, at the body origin) enters
    % plant.wrenchSum as its external input at every G0 step; absent means zero.
    % Hand value: with rate control at hover and a pure force at the origin (no torque, centre of mass at the origin,
    % ADR-0005 D32) the attitude stays level and the rotors keep their commands, so the velocity changes by F t / m.

    methods (TestClassSetup)
        function addFolders(testCase)
            root = fileparts(fileparts(mfilename("fullpath")));
            for folder = ["src", "tools", "config/vehicle", "config/alloc", "config/ctrl", "config/estimator", "config/profiles", "config/env", "config/power"]
                testCase.applyFixture(matlab.unittest.fixtures.PathFixture(fullfile(root, folder)));
            end
        end
    end

    methods (Test)
        function absentEqualsZeroAtZeroTolerance(testCase)
            cfg = loopExternalWrenchTest.cfg(0.2);
            a = run_loop(cfg);
            cfg.external_wrench = struct("force_frd_n", zeros(3, 1), "torque_frd_nm", zeros(3, 1));
            b = run_loop(cfg);
            testCase.verifyEqual(b, a, "the default is a zero ExternalWrench, bit for bit");
        end

        function constantForceGivesTheExpectedVelocityChange(testCase)
            % F = (0.6, -0.4, 0.3) N for 0.5 s on m = 2.0643 kg: dv = F t / m = (0.145327, -0.096885, 0.072664) m/s.
            cfg = loopExternalWrenchTest.cfg(0.5);
            base = run_loop(cfg);
            force = [0.6; -0.4; 0.3];
            cfg.external_wrench = struct("force_frd_n", force, "torque_frd_nm", zeros(3, 1));
            pushed = run_loop(cfg);
            m = rigid_body_params().rigid_body_params.mass_kg;
            dv = pushed.state(end, 4:6)' - base.state(end, 4:6)';
            testCase.verifyEqual(dv, force * 0.5 / m, "AbsTol", 1e-9);
            testCase.verifyEqual(dv, [0.145327; -0.096885; 0.072664], "AbsTol", 1e-6);
            testCase.verifyEqual(pushed.rotor_speed_rad_s, base.rotor_speed_rad_s, "AbsTol", 1e-9, "rotors unchanged");
            testCase.verifyEqual(pushed.state(:, 7:13), base.state(:, 7:13), "AbsTol", 1e-12, "attitude and rates unchanged");
        end

        function forceIsInFrdAndRotatedToNed(testCase)
            % Yaw +90 deg (FRD x = NED east, FRD y = NED south): FRD (0.6, -0.4, 0.3) N is NED (0.4, 0.6, 0.3) N, so over
            % 0.5 s dv_ned = (0.096885, 0.145327, 0.072664) m/s.
            cfg = loopExternalWrenchTest.cfg(0.5);
            q0 = [cos(pi / 4); 0; 0; sin(pi / 4)];
            cfg.initial_state(7:10) = q0;
            base = run_loop(cfg);
            force = [0.6; -0.4; 0.3];
            cfg.external_wrench = struct("force_frd_n", force, "torque_frd_nm", zeros(3, 1));
            pushed = run_loop(cfg);
            m = rigid_body_params().rigid_body_params.mass_kg;
            dv = pushed.state(end, 4:6)' - base.state(end, 4:6)';
            testCase.verifyEqual(dv, frames.rotateBodyToWorld(q0, force) * 0.5 / m, "AbsTol", 1e-9);
            testCase.verifyEqual(dv, [0.4; 0.6; 0.3] * 0.5 / m, "AbsTol", 1e-9);
            testCase.verifyEqual(dv, [0.096885; 0.145327; 0.072664], "AbsTol", 1e-6);
        end

        function torqueActsFromTheFirstStep(testCase)
            % The k = 0 wrench includes the external torque: the roll-rate derivative seen by the D term makes the first
            % torque setpoint non-zero and negative (it opposes a positive roll torque).
            cfg = loopExternalWrenchTest.cfg(0.002);
            base = run_loop(cfg);
            cfg.external_wrench = struct("force_frd_n", zeros(3, 1), "torque_frd_nm", [0.1; 0; 0]);
            log = run_loop(cfg);
            testCase.verifyEqual(base.torque_sp(1, 1), 0, "AbsTol", 1e-12);
            testCase.verifyLessThan(log.torque_sp(1, 1), -1e-4);
        end

        function constantTorqueTurnsTheBody(testCase)
            % A yaw torque about the origin turns the body against the controller: the yaw rate becomes positive.
            cfg = loopExternalWrenchTest.cfg(0.1);
            cfg.external_wrench = struct("force_frd_n", zeros(3, 1), "torque_frd_nm", [0; 0; 0.05]);
            log = run_loop(cfg);
            testCase.verifyGreaterThan(log.state(end, 13), 0.01);
        end

        function badExternalWrenchIsRejected(testCase)
            cfg = loopExternalWrenchTest.cfg(0.1);
            bad = cfg; bad.external_wrench = struct("force_frd_n", [0; 0], "torque_frd_nm", zeros(3, 1));
            testCase.verifyError(@() run_loop(bad), "loop:config");
            bad = cfg; bad.external_wrench = struct("force_frd_n", zeros(3, 1), "torque_frd_nm", [0; NaN; 0]);
            testCase.verifyError(@() run_loop(bad), "loop:config");
            bad = cfg; bad.external_wrench = struct("force_frd_n", zeros(3, 1));
            testCase.verifyError(@() run_loop(bad), "loop:config");
            bad = cfg; bad.external_wrench = zeros(6, 1);
            testCase.verifyError(@() run_loop(bad), "loop:config");
            bad = cfg; bad.external_wrench = struct("force_frd_n", zeros(3, 1), "torque_frd_nm", zeros(3, 1), "extra", 1);
            testCase.verifyError(@() run_loop(bad), "loop:config");
            bad = cfg; bad.external_wrench = struct("force_frd_n", [0 0 0], "torque_frd_nm", zeros(3, 1));
            testCase.verifyError(@() run_loop(bad), "loop:config");
            bad = cfg; bad.external_wrench = struct("force_frd_n", sparse(zeros(3, 1)), "torque_frd_nm", zeros(3, 1));
            testCase.verifyError(@() run_loop(bad), "loop:config");
            bad = cfg; bad.external_wrench = struct("force_frd_n", [Inf; 0; 0], "torque_frd_nm", zeros(3, 1));
            testCase.verifyError(@() run_loop(bad), "loop:config");
            ok = cfg; ok.external_wrench = struct("torque_frd_nm", zeros(3, 1), "force_frd_n", zeros(3, 1));   % any field order
            testCase.verifyEqual(run_loop(ok), run_loop(cfg));
        end
    end

    methods (Static)
        function cfg = cfg(duration)
            % In the air at 10 m, level, at rest, hover thrust of the x500_corrected profile, zero rate setpoint.
            cfg = struct("duration_s", duration, "profile", "x500_corrected", ...
                "initial_state", [0; 0; -10; 0; 0; 0; 1; 0; 0; 0; 0; 0; 0], ...
                "rates_sp_rad_s", zeros(3, 1), "thrust_sp", [0; 0; -0.5963]);
        end
    end
end
