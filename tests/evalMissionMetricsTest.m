classdef evalMissionMetricsTest < matlab.unittest.TestCase
    % eval.missionMetrics on made-up logs with known answers (issue #319), 1 kHz.

    methods (TestClassSetup)
        function addFolders(testCase)
            root = fileparts(fileparts(mfilename("fullpath")));
            testCase.applyFixture(matlab.unittest.fixtures.PathFixture(fullfile(root, "src")));
        end
    end

    methods (Static)
        function s = segment(start, measure, varargin)
            s = struct("start_s", start, "position_m", NaN(3, 1), "velocity_m_s", NaN(3, 1), "acceleration_m_s2", NaN(3, 1), ...
                "yaw_rad", 0, "origin", "home", "shaped", false, "attitude_rad", NaN(3, 1), "thrust", NaN, "measure", measure);
            for k = 1:2:numel(varargin), s.(varargin{k}) = varargin{k + 1}; end
        end

        function [log, t] = still(duration)
            t = (0:0.001:duration)';
            log = struct("time_s", t, "state", [repmat([3 4 -5 0 0 0 1 0 0 0], numel(t), 1), zeros(numel(t), 3)]);
        end

        function y = ramp(t, start, rise)
            y = min(max((t - start) / rise, 0), 1);
        end
    end

    methods (Test)
        function everyQuantity(testCase)
            seg = @evalMissionMetricsTest.segment;
            ramp = @evalMissionMetricsTest.ramp;
            [log, t] = evalMissionMetricsTest.still(26);
            mission.segments = [seg(0, 0, "position_m", [0; 0; 0]), ...
                seg(1, 1, "position_m", [-2; 0; 0]), ...                             % from 3 to 1, ends at 0.9: 5 % too far
                seg(6, 2, "position_m", [0; 0.5; 0], "origin", "here"), ...           % from 4 to 4.5
                seg(11, 3, "velocity_m_s", [0; 0; -1]), ...
                seg(16, 1, "attitude_rad", [-0.2; 0; 0], "thrust", 0.5), ...
                seg(21, 2, "acceleration_m_s2", [0; 1.5; 0])];
            log.state(:, 1) = 3 - 2.1 * ramp(t, 1, 1);
            log.state(:, 2) = 4 + 0.5 * ramp(t, 6, 0.5);
            log.state(:, 6) = -ramp(t, 11, 2);
            roll = -0.2 * ramp(t, 16, 0.4);
            log.state(:, 7:8) = [cos(roll / 2), sin(roll / 2)];
            log.state(:, 5) = 1.5 * max(t - 21, 0);
            m = eval.missionMetrics(mission, log);
            testCase.verifyEqual([m.segment], 2:6);
            testCase.verifyEqual([m.quantity], ["position", "position", "velocity", "attitude", "acceleration"]);
            testCase.verifyEqual([m.axis], [1 2 3 1 2]);
            testCase.verifyEqual([m.step], [-2 0.5 -1 -0.2 1.5], "AbsTol", 1e-9);
            testCase.verifyEqual([m.rise_s], [0.8 0.4 1.6 0.32 0.008], "AbsTol", 0.0021);
            testCase.verifyEqual([m.settle_s], [0.98 0.49 1.96 0.392 0.01], "AbsTol", 0.0021);
            testCase.verifyEqual([m.overshoot_pct], zeros(1, 5), "AbsTol", 1e-6);
            testCase.verifyEqual([m.error_pct], [5 0 0 0 0], "AbsTol", 1e-6);
        end

        function accelerationStepAfterAnother(testCase)
            % From -1 to 1 m/s^2: the samples across the step belong to neither side of it.
            seg = @evalMissionMetricsTest.segment;
            [log, t] = evalMissionMetricsTest.still(6);
            mission.segments = [seg(0, 0, "acceleration_m_s2", -ones(3, 1)), seg(3, 1, "acceleration_m_s2", ones(3, 1))];
            log.state(:, 4) = -t + 2 * max(t - 3, 0);
            m = eval.missionMetrics(mission, log);
            testCase.verifyEqual([m.step, m.error_pct], [2 0], "AbsTol", 1e-9);
        end

        function headingStepsCrossTheHalfTurn(testCase)
            % 170 deg to -150 deg is 40 deg to the right, not 320 to the left; 10 % too far at first, then exact.
            seg = @evalMissionMetricsTest.segment;
            ramp = @evalMissionMetricsTest.ramp;
            deg = @frames.degToRad;
            [log, t] = evalMissionMetricsTest.still(16);
            up = {"position_m", zeros(3, 1)};
            mission.segments = [seg(0, 0, up{:}, "yaw_rad", deg(170)), seg(1, 4, up{:}, "yaw_rad", deg(-150)), ...
                seg(8, 4, up{:}, "yaw_rad", deg(170))];
            psi = deg(170) + deg(44) * ramp(t, 1, 1) - deg(4) * ramp(t, 3, 1) - deg(40) * ramp(t, 8, 2);
            log.state(:, [7 10]) = [cos(psi / 2), sin(psi / 2)];
            [m, holds] = eval.missionMetrics(mission, log);
            testCase.verifyEqual([m.quantity], ["heading", "heading"]);
            testCase.verifyEqual([m.axis], [4 4]);
            testCase.verifyEqual([m.step], deg([40 -40]), "AbsTol", 1e-9);
            testCase.verifyEqual([m.overshoot_pct], [10 0], "AbsTol", 1e-6);
            testCase.verifyEqual([m.error_pct], [0 0], "AbsTol", 1e-6);
            testCase.verifyEqual(m(2).rise_s, 1.6, "AbsTol", 0.0021);
            testCase.verifyEqual([m.coupling_m], [0 0], "the position stays");
            testCase.verifyEqual([m.coupling_heading_rad], [NaN NaN], "the heading is the step");
            testCase.verifyEmpty(holds);
        end

        function severalAxesAndWhatTheyDisturb(testCase)
            seg = @evalMissionMetricsTest.segment;
            ramp = @evalMissionMetricsTest.ramp;
            [log, t] = evalMissionMetricsTest.still(8);
            mission.segments = [seg(0, 0, "position_m", zeros(3, 1)), seg(1, [1 3], "position_m", [2; 0; -1])];
            log.state(:, 1) = 3 + 2 * ramp(t, 1, 1);
            log.state(:, 3) = -5 - ramp(t, 1, 0.5);
            log.state(:, 2) = 4 - 0.3 * ramp(t, 1, 0.5) + 0.3 * ramp(t, 2, 1);
            psi = 0.1 * ramp(t, 1, 0.5) - 0.1 * ramp(t, 2, 1);
            log.state(:, [7 10]) = [cos(psi / 2), sin(psi / 2)];
            m = eval.missionMetrics(mission, log);
            testCase.verifyEqual([m.segment; m.axis], [2 2; 1 3]);
            testCase.verifyEqual([m.step], [2 -1], "AbsTol", 1e-9);
            testCase.verifyEqual([m.rise_s], [0.8 0.4], "AbsTol", 0.0021);
            testCase.verifyEqual([m.coupling_m], [0.3 0.3], "AbsTol", 1e-9, "y only: x and z have a new setpoint");
            testCase.verifyEqual([m.coupling_heading_rad], [0.1 0.1], "AbsTol", 1e-9);
        end

        function holdsUnderAPush(testCase)
            % Out to 0.4 m in 1 s and back in 2 s: below 10 % from 2.8 s on. Then a leg at 3 m/s that loses 1 m/s for a moment.
            seg = @evalMissionMetricsTest.segment;
            ramp = @evalMissionMetricsTest.ramp;
            [log, t] = evalMissionMetricsTest.still(20);
            up = {"position_m", [0; 0; 1]};
            leg = {"position_m", [NaN; NaN; 1], "velocity_m_s", [3; 0; NaN]};
            mission.segments = [seg(0, 0, up{:}), seg(2, 0, up{:}), seg(10, 0, leg{:}), seg(14, 0, leg{:})];
            push = 0.4 * (ramp(t, 2, 1) - ramp(t, 3, 2));
            log.state(:, 3) = -4;
            log.state(1, 3) = -5;   % home
            log.state(:, 2) = 4 + push;
            log.state(:, 4) = 3 * ramp(t, 10, 1) - ramp(t, 14, 1) + ramp(t, 15, 2);
            % The heading passes +-180 deg: setpoint 179 deg, 4 deg to the right of it from 15 s on, and it stays there.
            [mission.segments.yaw_rad] = deal(frames.degToRad(179));
            psi = frames.degToRad(179) + frames.degToRad(4) * ramp(t, 14, 1);
            log.state(:, [7 10]) = [cos(psi / 2), sin(psi / 2)];
            [m, holds] = eval.missionMetrics(mission, log);
            testCase.verifyEmpty(m);
            testCase.verifyEqual([holds.segment], [2 4]);
            testCase.verifyEqual([holds.position_max_m], [0.4 0], "AbsTol", 1e-9);
            testCase.verifyEqual(holds(1).position_rms_m, 0.4 / sqrt(8), "AbsTol", 1e-3);   % triangle of 3 s in 8 s: 0.4 sqrt(3/8/3)
            testCase.verifyEqual([holds.speed_max_m_s], [NaN 1], "AbsTol", 1e-9);
            testCase.verifyEqual([holds(1).recovery_position_s, holds(2).recovery_speed_s], [2.8 2.8], "AbsTol", 0.0021);
            testCase.verifyEqual(holds(1).recovery_speed_s, NaN);
            testCase.verifyEqual([holds.heading_max_rad], frames.degToRad([0 4]), "AbsTol", 1e-9);
            testCase.verifyEqual(holds(2).recovery_heading_s, Inf);
        end

        function theWrongWayIsAResultNotAnError(testCase)
            seg = @evalMissionMetricsTest.segment;
            [log, t] = evalMissionMetricsTest.still(6);
            mission.segments = [seg(0, 0, "position_m", zeros(3, 1)), seg(1, 1, "position_m", [1; 0; 0])];
            log.state(:, 1) = 3 - 0.5 * evalMissionMetricsTest.ramp(t, 1, 1);
            m = eval.missionMetrics(mission, log);
            testCase.verifyEqual([m.rise_s, m.overshoot_pct, m.settle_s], [NaN NaN Inf]);
            testCase.verifyEqual(m.error_pct, 150, "AbsTol", 1e-9);
        end

        function noStepIsAnError(testCase)
            log = evalMissionMetricsTest.still(5);
            mission.segments = evalMissionMetricsTest.segment(0, 1, "position_m", zeros(3, 1));
            testCase.verifyError(@() eval.missionMetrics(mission, log), "eval:input");
            % A window of 2 s is too short, also when the vehicle goes the wrong way; so is a log without the segment.
            seg = @evalMissionMetricsTest.segment;
            mission.segments = [seg(0, 0, "position_m", zeros(3, 1)), seg(3, 1, "position_m", [1; 0; 0])];
            log.state(:, 1) = 3 - evalMissionMetricsTest.ramp(log.time_s, 3, 1);
            testCase.verifyError(@() eval.missionMetrics(mission, log), "eval:input");
            mission.segments(2).start_s = 6;
            testCase.verifyError(@() eval.missionMetrics(mission, log), "eval:input");
        end
    end
end
